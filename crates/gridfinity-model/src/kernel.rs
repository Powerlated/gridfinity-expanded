//! The construction vocabulary a Gridfinity body is stated in.
//!
//! A bin, a baseplate and a sub-bin insert are each built from **five**
//! operations and nothing else:
//!
//! 1. **Profile** -- planning a closed two-dimensional region: one outer loop
//!    of lines and arcs followed by its holes. Profiles are the only geometry
//!    this crate authors itself, and [`Profile`] is the whole of that type.
//! 2. **Extrude** -- [`FeatureKernel::prism`], a profile swept straight up.
//! 3. **Loft** -- [`FeatureKernel::loft`], a stack of profiles at stated
//!    heights blended into one body. The peg's three rings and the insert's
//!    base chamfer are the only lofts the model asks for.
//! 4. **Boolean** -- [`FeatureKernel::boolean`], a cut, fuse or common between
//!    two bodies. A sloped floor is one of these too: a cut whose tool is a
//!    half space rather than a built body, which is why
//!    [`FeatureKernel::cut_half_space`] is a member of this operation and not a
//!    sixth one. Its origin and normal are the tool.
//! 5. **Fillet** -- [`FeatureKernel::fillet`], edges named by midpoint blended
//!    to a radius. The model never asks a backend which edges exist; it names
//!    the ones its own planning put there.
//!
//! Everything else on the trait -- [`FeatureKernel::bounds`],
//! [`FeatureKernel::volume`], [`FeatureKernel::shell_volumes`],
//! [`FeatureKernel::is_valid`] -- is a **read-only query**. Queries build
//! nothing; they are how the model checks that what it asked for is what it
//! got, and how it refuses when it is not.
//!
//! Concrete topology is absent by construction: a backend owns an opaque
//! [`FeatureKernel::Shape`] and this crate never looks inside one. That is what
//! keeps `gridfinity-model` free of any kernel dependency; the implementations
//! live in `gridfinity-model-backends`.

use gridfinity_sketch::sketch::Seg;

/// A closed planar region: one outer loop, then one loop per hole.
pub type Profile = Vec<Vec<Seg>>;

/// Which boolean to take between two bodies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Boolean {
    /// Object minus tool.
    Cut,
    /// Object joined with tool.
    Fuse,
    /// What the two bodies share.
    Common,
}

/// One edge to blend, named by a point on it rather than by a topological id.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilletEdge {
    /// A point on the edge, in millimetres.
    pub midpoint: [f64; 3],
    /// The rolling-ball radius, in millimetres.
    pub radius: f64,
}

/// A body's axis-aligned bounding box, in millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    /// The low corner.
    pub min: [f64; 3],
    /// The high corner.
    pub max: [f64; 3],
}

/// The five operations and four queries a parametric Gridfinity body is built
/// from. See the module documentation for what each one means.
///
/// Errors are the backend's own text. `gridfinity-model` wraps them in a
/// [`crate::ModelError`] naming the step that refused, so a caller never has to
/// read backend prose to tell a bad `Params` from a kernel failure.
pub trait FeatureKernel {
    /// The backend's opaque body. This crate never inspects one.
    type Shape;

    /// This backend's name, as it reads in an error message.
    const NAME: &'static str;

    /// **Extrude**: `profile` swept from `z` through `dz`.
    fn prism(profile: &Profile, z: f64, dz: f64) -> Result<Self::Shape, String>;
    /// **Loft**: the sections blended in the order given, each at its height.
    fn loft(sections: &[(Profile, f64)]) -> Result<Self::Shape, String>;
    /// **Boolean**: `object` against `tool`.
    fn boolean(
        object: &Self::Shape,
        tool: &Self::Shape,
        operation: Boolean,
    ) -> Result<Self::Shape, String>;
    /// **Boolean** against an implicit tool: cut away the side of the plane
    /// through `origin` that `normal` points to.
    fn cut_half_space(
        shape: &Self::Shape,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> Result<Self::Shape, String>;
    /// **Fillet**: blend each named edge to its radius, matching an edge to a
    /// request within `tolerance`.
    fn fillet(
        shape: &Self::Shape,
        edges: &[FilletEdge],
        tolerance: f64,
    ) -> Result<Self::Shape, String>;

    /// Query: the body's bounding box.
    fn bounds(shape: &Self::Shape) -> Result<Bounds, String>;
    /// Query: the body's enclosed volume, in cubic millimetres.
    fn volume(shape: &Self::Shape) -> Result<f64, String>;
    /// Query: one signed volume per shell, positive for material.
    fn shell_volumes(shape: &Self::Shape) -> Result<Vec<f64>, String>;
    /// Query: whether the body is a sound solid.
    fn is_valid(shape: &Self::Shape) -> Result<bool, String>;
}
