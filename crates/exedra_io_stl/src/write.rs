// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Facet, PREFIX, RECORD, WriteError};
use core::fmt;

/// Failure to encode a triangle stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum EncodeError {
    /// Solid names must contain printable ASCII without leading or trailing whitespace.
    InvalidName,
    /// An ASCII record cannot carry a nonzero binary attribute word.
    Attribute {
        /// Zero-based facet number.
        facet: usize,
    },
    /// A referenced vertex is missing.
    #[cfg(feature = "mesh")]
    InvalidIndex {
        /// Zero-based facet number.
        facet: usize,
        /// Position in this triangle.
        corner: usize,
        /// Original source index before conversion.
        index: i64,
    },
    /// A triangle has no numerically resolvable normal.
    #[cfg(feature = "mesh")]
    Degenerate {
        /// Zero-based facet number.
        facet: usize,
    },
    /// The binary count cannot fit the 32-bit header.
    TooManyFacets,
    /// The source returned a different number of records than promised.
    CountMismatch,
    /// A normal or vertex component is not finite.
    NonFinite {
        /// Zero-based facet number.
        facet: usize,
    },
}
impl fmt::Display for EncodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "cannot encode STL: {self:?}")
    }
}
impl core::error::Error for EncodeError {}

/// Write binary STL to a caller-owned destination. Delivers one header and
/// then one 50-byte record per facet. On success returns the facet count.
///
/// # Errors
/// Refuses nonfinite values and unrepresentable or inconsistent counts.
/// A sink error stops output immediately. The destination may retain a prefix.
pub fn write_binary<E>(
    header: &[u8; 80],
    facets: impl IntoIterator<Item = Facet, IntoIter: ExactSizeIterator>,
    write: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<usize, WriteError<EncodeError, E>> {
    binary(header, facets.into_iter().map(Ok), write)
}

fn binary<E>(
    header: &[u8; 80],
    facets: impl ExactSizeIterator<Item = Result<Facet, EncodeError>>,
    mut write: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<usize, WriteError<EncodeError, E>> {
    let count = facets.len();
    let declared =
        u32::try_from(count).map_err(|_| WriteError::Format(EncodeError::TooManyFacets))?;
    let mut prefix = [0; PREFIX];
    prefix[..80].copy_from_slice(header);
    prefix[80..].copy_from_slice(&declared.to_le_bytes());
    write(&prefix).map_err(WriteError::Sink)?;
    let mut written = 0;
    for item in facets {
        if written == count {
            return Err(WriteError::Format(EncodeError::CountMismatch));
        }
        let facet = item.map_err(WriteError::Format)?;
        let mut record = [0; RECORD];
        for (slot, value) in record
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .zip(facet.normal.iter().chain(facet.vertices.as_flattened()))
        {
            if !value.is_finite() {
                return Err(WriteError::Format(EncodeError::NonFinite {
                    facet: written,
                }));
            }
            slot.copy_from_slice(&value.to_le_bytes());
        }
        record[48..].copy_from_slice(&facet.attribute.to_le_bytes());
        write(&record).map_err(WriteError::Sink)?;
        written += 1;
    }
    if written != count {
        return Err(WriteError::Format(EncodeError::CountMismatch));
    }
    Ok(written)
}

/// Write a single ASCII STL solid to a caller-owned destination.
///
/// Emits the shortest round-trippable scientific notation for each `f32`.
/// A name can be empty or contain printable ASCII without surrounding
/// whitespace. The return value counts successful facets.
///
/// # Errors
/// Rejects invalid names, nonfinite values and nonzero binary attributes.
/// Stops at the first sink error. Output may contain a prefix on failure.
pub fn write_ascii<E>(
    name: &str,
    facets: impl IntoIterator<Item = Facet>,
    write: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<usize, WriteError<EncodeError, E>> {
    ascii(name, facets.into_iter().map(Ok), write)
}

fn ascii<E>(
    name: &str,
    facets: impl Iterator<Item = Result<Facet, EncodeError>>,
    mut write: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<usize, WriteError<EncodeError, E>> {
    use core::fmt::Write;
    if name.trim_ascii() != name || !name.bytes().all(|b| b.is_ascii_graphic() || b == b' ') {
        return Err(WriteError::Format(EncodeError::InvalidName));
    }
    let mut emit = |chunk: &[u8]| write(chunk).map_err(WriteError::Sink);
    emit(b"solid ")?;
    emit(name.as_bytes())?;
    emit(b"\n")?;
    let mut count = 0;
    for facet in facets {
        let f = facet.map_err(WriteError::Format)?;
        if f.attribute != 0 {
            return Err(WriteError::Format(EncodeError::Attribute { facet: count }));
        }
        if !f
            .normal
            .iter()
            .chain(f.vertices.as_flattened())
            .all(|v| v.is_finite())
        {
            return Err(WriteError::Format(EncodeError::NonFinite { facet: count }));
        }
        let mut record = TextRecord {
            bytes: [0; 384],
            len: 0,
        };
        let [x, y, z] = f.normal;
        writeln!(record, "  facet normal {x:e} {y:e} {z:e}\n    outer loop").unwrap();
        for [x, y, z] in f.vertices {
            writeln!(record, "      vertex {x:e} {y:e} {z:e}").unwrap();
        }
        record.write_str("    endloop\n  endfacet\n").unwrap();
        emit(&record.bytes[..record.len])?;
        count += 1;
    }
    emit(b"endsolid ")?;
    emit(name.as_bytes())?;
    emit(b"\n")?;
    Ok(count)
}

// A finite f32 needs at most nine significant digits, a sign, a decimal
// point and a signed two-digit exponent. Twelve such fields plus the
// fixed record text fit well under 384 bytes.
struct TextRecord {
    bytes: [u8; 384],
    len: usize,
}
impl fmt::Write for TextRecord {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.bytes[self.len..self.len + s.len()].copy_from_slice(s.as_bytes());
        self.len += s.len();
        Ok(())
    }
}

/// Stream triangles from signed or unsigned indices directly to binary STL.
/// The normal follows the supplied vertex order. Attribute words are zero.
///
/// # Errors
/// Also rejects out-of-bounds indices, nonfinite points and triangles with
/// no resolvable normal. Earlier triangles may already have been delivered.
#[cfg(feature = "mesh")]
pub fn write_binary_indexed<I: Copy + Into<i64>, E>(
    header: &[u8; 80],
    positions: &[[f32; 3]],
    triangles: &[[I; 3]],
    write: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<usize, WriteError<EncodeError, E>> {
    binary(header, indexed(positions, triangles), write)
}

/// Stream indexed geometry to ASCII STL with a normal derived from winding.
/// The same checks apply as in [`write_binary_indexed`] and [`write_ascii`].
#[cfg(feature = "mesh")]
pub fn write_ascii_indexed<I: Copy + Into<i64>, E>(
    name: &str,
    positions: &[[f32; 3]],
    triangles: &[[I; 3]],
    write: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<usize, WriteError<EncodeError, E>> {
    ascii(name, indexed(positions, triangles), write)
}

#[cfg(feature = "mesh")]
fn indexed<I: Copy + Into<i64>>(
    positions: &[[f32; 3]],
    triangles: &[[I; 3]],
) -> impl ExactSizeIterator<Item = Result<Facet, EncodeError>> {
    use exedra_math::{cross, normalize, sub};
    triangles.iter().enumerate().map(|(facet, triangle)| {
        let mut vertices = [[0.; 3]; 3];
        for (corner, &label) in triangle.iter().enumerate() {
            let index = label.into();
            let &point = usize::try_from(index)
                .ok()
                .and_then(|i| positions.get(i))
                .ok_or(EncodeError::InvalidIndex {
                    facet,
                    corner,
                    index,
                })?;
            if !point.iter().all(|x| x.is_finite()) {
                return Err(EncodeError::NonFinite { facet });
            }
            vertices[corner] = point;
        }
        let [a, b, c] = vertices.map(|p| p.map(f64::from));
        let direction =
            normalize(cross(sub(b, a), sub(c, a))).ok_or(EncodeError::Degenerate { facet })?;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "unit normal components always fit the STL range"
        )]
        let normal = direction.map(|x| x as f32);
        Ok(Facet {
            normal,
            vertices,
            attribute: 0,
        })
    })
}
