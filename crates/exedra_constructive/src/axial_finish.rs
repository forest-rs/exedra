// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The profile an axial finish leaves: the corners where segments sharing
//! a tag meet, treated by the shared profile corner treatment.

use crate::ir::CornerFinish;
use crate::profile::{FromProfileError, Profile2, SegTag, ToProfileError};
use alloc::vec::Vec;
use exedra_curves::profile::{CornerError, CornerTreatment, LoopRef, ProfilePolicy};

/// Why an axial finish could not treat its profile.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum AxialFinishError {
    /// No corner lies between two segments carrying the tag.
    NoCorners {
        /// The tag.
        tag: SegTag,
    },
    /// The profile has no shared form to treat.
    Profile(ToProfileError),
    /// The shared corner treatment refused the corners.
    Corner(CornerError),
    /// The treated profile has no constructive form.
    Treated(FromProfileError),
}

impl core::fmt::Display for AxialFinishError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NoCorners { tag } => {
                write!(f, "no corner lies between two segments tagged {}", tag.0)
            }
            Self::Profile(error) => error.fmt(f),
            Self::Corner(error) => error.fmt(f),
            Self::Treated(error) => error.fmt(f),
        }
    }
}

impl core::error::Error for AxialFinishError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::NoCorners { .. } => None,
            Self::Profile(error) => Some(error),
            Self::Corner(error) => Some(error),
            Self::Treated(error) => Some(error),
        }
    }
}

/// `profile` with every corner between two segments tagged `tag` treated
/// by `finish`, the faces it makes tagged `transition`, or `tag` without
/// one, validated under `policy`.
pub(crate) fn treated(
    profile: &Profile2,
    tag: SegTag,
    finish: CornerFinish,
    transition: Option<SegTag>,
    policy: &ProfilePolicy,
) -> Result<Profile2, AxialFinishError> {
    let shared = profile
        .to_profile(policy)
        .map_err(AxialFinishError::Profile)?;
    let selected: Vec<_> = shared
        .corners()
        .map(|corner| corner.segment)
        .filter(|at| {
            let segments = match at.loop_ref {
                LoopRef::Outer => shared.outer(),
                LoopRef::Hole(hole) => &shared.holes()[hole],
            }
            .segments();
            let next = (at.segment + 1) % segments.len();
            segments[at.segment].tag == Some(tag) && segments[next].tag == Some(tag)
        })
        .collect();
    if selected.is_empty() {
        return Err(AxialFinishError::NoCorners { tag });
    }
    let treatment = match finish {
        CornerFinish::Fillet { radius } => CornerTreatment::fillet(radius),
        CornerFinish::Chamfer { distance } => CornerTreatment::chamfer(distance),
    }
    .tagged(transition.unwrap_or(tag));
    let result = shared
        .with_corners(selected, treatment, policy)
        .map_err(AxialFinishError::Corner)?;
    Profile2::from_profile(&result.profile).map_err(AxialFinishError::Treated)
}
