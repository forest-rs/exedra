// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

#![no_std]
#![doc = include_str!("../README.md")]

use core::{error::Error, fmt};

/// A failed exchange write. The destination may have received a prefix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WriteError<F, E> {
    /// The input or its encoding violated the format's contract.
    Format(F),
    /// The callback could not accept a complete chunk.
    Sink(E),
}

impl<F: fmt::Display, E: fmt::Display> fmt::Display for WriteError<F, E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Format(error) => error.fmt(f),
            Self::Sink(error) => write!(f, "output failed: {error}"),
        }
    }
}

impl<F: Error + 'static, E: Error + 'static> Error for WriteError<F, E> {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Format(error) => Some(error),
            Self::Sink(error) => Some(error),
        }
    }
}

/// A chunk would exceed the destination buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OutOfSpace {
    /// Bytes successfully written before this chunk.
    pub written: usize,
    /// Size of the rejected chunk in bytes.
    pub requested: usize,
}

impl fmt::Display for OutOfSpace {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "cannot fit {} bytes after {} bytes of output",
            self.requested, self.written
        )
    }
}
impl Error for OutOfSpace {}

/// Create a callback that fills a caller-owned buffer from the beginning.
///
/// Rejects a chunk before copying any of it if it would not fit. On success
/// the remaining slice starts at the first unwritten byte.
///
/// ```
/// use exedra_io::{OutOfSpace, slice_sink};
///
/// let mut storage = [0; 8];
/// let mut free = storage.as_mut_slice();
/// {
///     let mut write = slice_sink(&mut free);
///     write(b"one").unwrap();
///     assert_eq!(write(b"second"), Err(OutOfSpace { written: 3, requested: 6 }));
/// }
/// assert_eq!(free.len(), 5);
/// assert_eq!(&storage, b"one\0\0\0\0\0");
/// ```
pub fn slice_sink<'a>(
    buffer: &'a mut &mut [u8],
) -> impl FnMut(&[u8]) -> Result<(), OutOfSpace> + 'a {
    let capacity = buffer.len();
    move |chunk| {
        let written = capacity - buffer.len();
        let target = buffer.split_off_mut(..chunk.len()).ok_or(OutOfSpace {
            written,
            requested: chunk.len(),
        })?;
        target.copy_from_slice(chunk);
        Ok(())
    }
}
