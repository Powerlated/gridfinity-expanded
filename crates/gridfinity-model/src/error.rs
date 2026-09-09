//! What a refusal to build a model says.
//!
//! Every public builder returns a [`ModelError`]: a [`Stage`] naming the step
//! that refused, the `what` it was working on, and the `detail` -- either this
//! crate's own explanation or the backend's verbatim text. The stages are the
//! construction vocabulary of [`crate::kernel::FeatureKernel`] plus the three
//! ways a build can be refused before any geometry is asked for, so a caller
//! can tell "you asked for an impossible bin" from "the kernel could not build
//! the bin you asked for" without reading the message.

use std::fmt;

/// The step of a build that refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// A `Params` that states no buildable model.
    InvalidParams,
    /// A `SubbinSpec` that states no buildable insert.
    InvalidSubbin,
    /// A model with no cells, which has no body to build.
    EmptyModel,
    /// Planning a two-dimensional profile to extrude or loft.
    Profile,
    /// Extruding a profile into a prism.
    Extrude,
    /// Lofting a stack of profiles.
    Loft,
    /// A boolean cut, fuse or common -- half-space trimming included, which is
    /// a cut whose tool is a half space.
    Boolean,
    /// Blending edges.
    Fillet,
    /// A validity, bounds or volume query on a finished body, or a body that
    /// failed one.
    Validation,
}

impl Stage {
    /// This stage's name, as it reads in an error message.
    pub fn as_str(self) -> &'static str {
        match self {
            Stage::InvalidParams => "invalid parameters",
            Stage::InvalidSubbin => "invalid sub-bin spec",
            Stage::EmptyModel => "empty model",
            Stage::Profile => "profile",
            Stage::Extrude => "extrude",
            Stage::Loft => "loft",
            Stage::Boolean => "boolean",
            Stage::Fillet => "fillet",
            Stage::Validation => "validation",
        }
    }
}

/// Why a model could not be built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelError {
    /// The step that refused.
    pub stage: Stage,
    /// What that step was working on, as a short noun phrase.
    pub what: String,
    /// This crate's explanation, or the backend's text verbatim.
    pub detail: String,
}

impl ModelError {
    /// A refusal from this crate, with no backend involved.
    pub fn new(stage: Stage, what: impl Into<String>, detail: impl Into<String>) -> ModelError {
        ModelError {
            stage,
            what: what.into(),
            detail: detail.into(),
        }
    }

    /// A refusal whose `what` is the whole of what there is to say.
    pub fn refused(stage: Stage, what: impl Into<String>) -> ModelError {
        let what = what.into();
        ModelError {
            stage,
            detail: what.clone(),
            what,
        }
    }
}

impl fmt::Display for ModelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.detail == self.what {
            write!(f, "{}: {}", self.stage.as_str(), self.what)
        } else {
            write!(f, "{} {}: {}", self.stage.as_str(), self.what, self.detail)
        }
    }
}

impl std::error::Error for ModelError {}

/// So a caller that only displays errors keeps working unchanged.
impl From<ModelError> for String {
    fn from(error: ModelError) -> String {
        error.to_string()
    }
}

/// Adds the stage and subject to a backend's own error text.
pub(crate) trait Staged<T> {
    fn staged(self, stage: Stage, what: &str) -> Result<T, ModelError>;
}

impl<T> Staged<T> for Result<T, String> {
    fn staged(self, stage: Stage, what: &str) -> Result<T, ModelError> {
        self.map_err(|detail| ModelError::new(stage, what, detail))
    }
}
