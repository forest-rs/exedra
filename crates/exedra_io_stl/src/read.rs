// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

mod ascii;

use super::{Facet, PREFIX, RECORD};
use core::{fmt, iter::FusedIterator};

/// Admission limits. The default admits up to one GiB and twenty million facets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Maximum input byte count, including the header.
    pub max_bytes: usize,
    /// Maximum number of triangles to decode.
    pub max_facets: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_bytes: 1 << 30,
            max_facets: 20_000_000,
        }
    }
}

/// The first rejected source location, using zero-based offsets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReadError {
    /// Byte offset within the original input.
    pub offset: usize,
    /// Facet number, or `None` for file-level failures.
    pub facet: Option<usize>,
    /// Failed check.
    pub problem: ReadProblem,
}

/// Reason the input could not be decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum ReadProblem {
    /// Byte limit exceeded.
    ByteLimit,
    /// Facet limit exceeded.
    FacetLimit,
    /// Missing binary header or count.
    Header,
    /// Declared facet count disagrees with the payload length.
    BinaryLength {
        /// Number of facets declared at offset 80.
        declared: u32,
        /// Actual bytes following the count.
        payload_bytes: usize,
    },
    /// Unexpected ASCII token, name or trailing content.
    Expected(&'static str),
    /// A normal or coordinate is not finite.
    NonFinite,
}

impl fmt::Display for ReadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "STL byte {}", self.offset)?;
        if let Some(i) = self.facet {
            write!(f, ", facet {i}")?;
        }
        write!(f, ": {:?}", self.problem)
    }
}
impl core::error::Error for ReadError {}

/// A borrowed STL file. The header and binary payload length are checked up front.
/// Values are decoded lazily by [`Self::facets`].
#[derive(Clone, Copy, Debug)]
pub struct Document<'a> {
    header: Header<'a>,
    payload: &'a [u8],
}

#[derive(Clone, Copy, Debug)]
enum Header<'a> {
    Binary(&'a [u8; 80]),
    Ascii {
        name: &'a str,
        end: usize,
        max_facets: usize,
    },
}

impl<'a> Document<'a> {
    /// Detect binary STL by an exact count and length match, even if its
    /// arbitrary header starts with `solid`. Otherwise try ASCII for a leading
    /// `solid` keyword. Use [`Self::binary`] or [`Self::ascii`] to force a format.
    pub fn parse(bytes: &'a [u8], limits: Limits) -> Result<Self, ReadError> {
        if bytes.len() > limits.max_bytes {
            return Err(file(limits.max_bytes, ReadProblem::ByteLimit));
        }
        if let Some((prefix, payload)) = bytes.split_first_chunk::<PREFIX>() {
            let count = u32::from_le_bytes(prefix[80..].try_into().unwrap());
            if payload.len().is_multiple_of(RECORD) && payload.len() / RECORD == count as usize {
                return Self::binary(bytes, limits);
            }
        }
        if bytes.trim_ascii_start().starts_with(b"solid") {
            Self::ascii(bytes, limits)
        } else {
            Self::binary(bytes, limits)
        }
    }

    /// Parse one ASCII solid. The opening name ends at the line break.
    /// The closing name may be omitted. If supplied it must match.
    pub fn ascii(bytes: &'a [u8], limits: Limits) -> Result<Self, ReadError> {
        if bytes.len() > limits.max_bytes {
            return Err(file(limits.max_bytes, ReadProblem::ByteLimit));
        }
        let mut rest = bytes.trim_ascii_start();
        let offset = bytes.len() - rest.len();
        let line = ascii::line(&mut rest);
        let name = line
            .strip_prefix(b"solid")
            .filter(|s| s.is_empty() || s[0].is_ascii_whitespace())
            .and_then(ascii::name)
            .ok_or_else(|| {
                file(
                    offset,
                    ReadProblem::Expected("solid followed by an optional ASCII name"),
                )
            })?;
        Ok(Self {
            header: Header::Ascii {
                name,
                end: bytes.len(),
                max_facets: limits.max_facets,
            },
            payload: rest,
        })
    }

    /// Original ASCII name, excluding surrounding whitespace.
    #[must_use]
    pub fn name(&self) -> Option<&'a str> {
        match self.header {
            Header::Ascii { name, .. } => Some(name),
            Header::Binary(_) => None,
        }
    }

    /// Parse binary STL, allowing arbitrary header bytes, including a
    /// leading `solid`. Requires exactly 50 bytes per declared triangle.
    pub fn binary(bytes: &'a [u8], limits: Limits) -> Result<Self, ReadError> {
        if bytes.len() > limits.max_bytes {
            return Err(file(limits.max_bytes, ReadProblem::ByteLimit));
        }
        let (prefix, payload) = bytes
            .split_first_chunk::<PREFIX>()
            .ok_or_else(|| file(bytes.len(), ReadProblem::Header))?;
        let declared = u32::from_le_bytes(prefix[80..].try_into().unwrap());
        if declared as usize > limits.max_facets {
            return Err(file(80, ReadProblem::FacetLimit));
        }
        if payload.len() / RECORD != declared as usize || !payload.len().is_multiple_of(RECORD) {
            return Err(file(
                80,
                ReadProblem::BinaryLength {
                    declared,
                    payload_bytes: payload.len(),
                },
            ));
        }
        Ok(Self {
            header: Header::Binary(prefix[..80].try_into().unwrap()),
            payload,
        })
    }

    /// Original binary header bytes.
    #[must_use]
    pub fn binary_header(&self) -> Option<&'a [u8; 80]> {
        match self.header {
            Header::Binary(h) => Some(h),
            Header::Ascii { .. } => None,
        }
    }

    /// Number of declared binary facets.
    #[must_use]
    pub fn declared_facets(&self) -> Option<usize> {
        self.binary_header().map(|_| self.payload.len() / RECORD)
    }

    /// Decode each facet once in file order, stopping at the first error.
    /// Iterate again to start over. No heap allocations are performed.
    /// Exhaustion checks the ASCII end marker and absence of trailing data.
    pub fn facets(&self) -> impl FusedIterator<Item = Result<Facet, ReadError>> + 'a {
        let mut rest = self.payload;
        let header = self.header;
        let mut failed = false;
        let mut index = 0;
        core::iter::from_fn(move || {
            if failed {
                return None;
            }
            let result = match header {
                Header::Binary(_) => {
                    let (bytes, tail) = rest.split_first_chunk::<RECORD>()?;
                    rest = tail;
                    binary_facet(bytes, index)
                }
                Header::Ascii {
                    name,
                    end,
                    max_facets,
                } => ascii::next(&mut rest, end, index, max_facets, name).transpose()?,
            };
            failed = result.is_err();
            index += 1;
            Some(result)
        })
        .fuse()
    }
}
fn file(offset: usize, problem: ReadProblem) -> ReadError {
    ReadError {
        offset,
        facet: None,
        problem,
    }
}
fn binary_facet(bytes: &[u8; RECORD], index: usize) -> Result<Facet, ReadError> {
    let mut values = [0.; 12];
    for (i, (value, bytes)) in values.iter_mut().zip(bytes.as_chunks::<4>().0).enumerate() {
        *value = f32::from_le_bytes(*bytes);
        if !value.is_finite() {
            return Err(ReadError {
                offset: PREFIX + index * RECORD + i * 4,
                facet: Some(index),
                problem: ReadProblem::NonFinite,
            });
        }
    }
    let [a, b, c, d, e, f, g, h, i, j, k, l] = values;
    Ok(Facet {
        normal: [a, b, c],
        vertices: [[d, e, f], [g, h, i], [j, k, l]],
        attribute: u16::from_le_bytes([bytes[48], bytes[49]]),
    })
}
