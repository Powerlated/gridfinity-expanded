//! Kernel-neutral planning of parametric Gridfinity bodies.
//!
//! This crate turns a [`Params`] into an inspectable [`program::Program`] and
//! nothing else. It depends on no geometry kernel. Programs contain profiles,
//! extrudes, lofts, booleans, fillets and explicit postconditions; execution
//! belongs to `gridfinity-model-backends`.
//!
//! To actually build something, pair it with a backend from
//! `gridfinity-model-backends`, which implements the trait over the in-tree
//! analytic kernel and over Open CASCADE:
//!
//! ```text
//! use gridfinity_model::Params;
//! use gridfinity_model_backends::AnalyticFeatures;
//!
//! let program = gridfinity_model::gridfinity::plan(&Params::rect(2, 1))?;
//! let shape = gridfinity_model_backends::execute_program::<AnalyticFeatures>(
//!     &program, &[],
//! )?;
//! ```
//!
//! That example is compiled and run as a doctest in `gridfinity-model-backends`,
//! which is the only side of the boundary where both halves are in scope.
//!
//! Every public builder validates its input first and refuses with a
//! [`ModelError`] naming the [`Stage`] that could not proceed.

pub mod error;
pub mod gridfinity;
pub mod layout;
pub mod printers;
pub mod program;
pub mod subbin;

pub use error::{ModelError, Stage};
pub use gridfinity::Params;
