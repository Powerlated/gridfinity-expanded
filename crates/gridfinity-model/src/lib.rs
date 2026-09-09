//! Kernel-neutral planning of parametric Gridfinity bodies.
//!
//! This crate turns a [`Params`] into a *construction program* and nothing
//! else. It depends on no geometry kernel -- `cargo tree -p gridfinity-model`
//! shows only `gridfinity-sketch` and an optional `serde` -- and states every
//! body in the five operations of [`kernel::FeatureKernel`]: profile, extrude,
//! loft, boolean and fillet, plus four read-only queries. See that module for
//! what each one means and for why a sloped floor is a boolean rather than a
//! sixth operation.
//!
//! To actually build something, pair it with a backend from
//! `gridfinity-model-backends`, which implements the trait over the in-tree
//! analytic kernel and over Open CASCADE:
//!
//! ```text
//! use gridfinity_model::Params;
//! use gridfinity_model_backends::AnalyticFeatures;
//!
//! let shape = gridfinity_model::gridfinity::try_build_features::<AnalyticFeatures>(
//!     &Params::rect(2, 1),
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
pub mod kernel;
pub mod layout;
pub mod printers;
#[path = "subbin_native.rs"]
pub mod subbin;

pub use error::{ModelError, Stage};
pub use gridfinity::Params;
