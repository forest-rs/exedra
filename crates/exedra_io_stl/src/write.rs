// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Facet, PREFIX, RECORD, WriteError};
use core::fmt;

/// Failure to encode a triangle stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum EncodeError {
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

pub(super) fn binary<E>(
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
