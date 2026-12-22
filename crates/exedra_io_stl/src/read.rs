// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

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

/// A borrowed STL file. The header and payload length are checked up front.
/// Values are decoded lazily by [`Self::facets`].
#[derive(Clone, Copy, Debug)]
pub struct Document<'a> {
    header: &'a [u8; 80],
    payload: &'a [u8],
}

impl<'a> Document<'a> {
    /// Parse binary STL, allowing arbitrary header bytes, including a
    /// leading `solid`. Requires exactly 50 bytes per declared triangle.
    pub fn binary(bytes: &'a [u8], limits: Limits) -> Result<Self, ReadError> {
        let file = |offset, problem| ReadError {
            offset,
            facet: None,
            problem,
        };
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
            header: prefix[..80].try_into().unwrap(),
            payload,
        })
    }

    /// Original binary header bytes.
    #[must_use]
    pub fn binary_header(&self) -> Option<&'a [u8; 80]> {
        Some(self.header)
    }

    /// Number of declared binary facets.
    #[must_use]
    pub fn declared_facets(&self) -> Option<usize> {
        Some(self.payload.len() / RECORD)
    }

    /// Decode each facet once in file order, stopping at the first error.
    /// Iterate again to start over. No heap allocations are performed.
    pub fn facets(&self) -> impl FusedIterator<Item = Result<Facet, ReadError>> + 'a {
        let mut chunks = self.payload.as_chunks::<RECORD>().0.iter().enumerate();
        let mut failed = false;
        core::iter::from_fn(move || {
            if failed {
                return None;
            }
            let (index, bytes) = chunks.next()?;
            let mut values = [0.; 12];
            for (i, value) in values.iter_mut().enumerate() {
                *value = f32::from_le_bytes(bytes[4 * i..4 * i + 4].try_into().unwrap());
                if !value.is_finite() {
                    failed = true;
                    return Some(Err(ReadError {
                        offset: PREFIX + index * RECORD + i * 4,
                        facet: Some(index),
                        problem: ReadProblem::NonFinite,
                    }));
                }
            }
            let [a, b, c, d, e, f, g, h, i, j, k, l] = values;
            Some(Ok(Facet {
                normal: [a, b, c],
                vertices: [[d, e, f], [g, h, i], [j, k, l]],
                attribute: u16::from_le_bytes([bytes[48], bytes[49]]),
            }))
        })
        .fuse()
    }
}
