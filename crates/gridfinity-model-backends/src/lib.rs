//! Concrete `FeatureKernel` implementations for `gridfinity-model`.
//!
//! `gridfinity-model` states a bin as profile, extrude, loft, boolean and
//! fillet operations and never names a kernel. This crate is where those
//! operations meet one: `AnalyticFeatures` drives the in-tree `gridfinity-brep`
//! kernel, `OcctFeatures` drives Open CASCADE, and the convenience functions
//! below build the three model kinds through each.
//!
//! ```
//! use gridfinity_model::Params;
//! use gridfinity_model::kernel::FeatureKernel;
//! use gridfinity_model_backends::AnalyticFeatures;
//!
//! let params = Params::rect(2, 1);
//! let shape = gridfinity_model_backends::try_build_analytic(&params)?;
//! assert!(AnalyticFeatures::volume(&shape)? > 0.0);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use gridfinity_model::ModelError;
use gridfinity_model::kernel::{Boolean, Bounds, FeatureKernel, FilletEdge, Profile};
use gridfinity_sketch::sketch::Seg;

/// The in-tree analytic BREP kernel.
pub enum AnalyticFeatures {}

impl FeatureKernel for AnalyticFeatures {
    type Shape = gridfinity_brep::Shape;
    const NAME: &'static str = "analytic";

    fn prism(profile: &Profile, z: f64, dz: f64) -> Result<Self::Shape, String> {
        gridfinity_brep::Shape::prism(
            &gridfinity_brep::occt_api::Profile {
                loops: profile.clone(),
            },
            z,
            dz,
        )
    }

    fn loft(sections: &[(Profile, f64)]) -> Result<Self::Shape, String> {
        let profiles: Vec<_> = sections
            .iter()
            .map(|(loops, _)| gridfinity_brep::occt_api::Profile {
                loops: loops.clone(),
            })
            .collect();
        let borrowed: Vec<_> = profiles
            .iter()
            .zip(sections)
            .map(|(profile, (_, z))| (profile, *z))
            .collect();
        gridfinity_brep::Shape::loft(&borrowed)
    }

    fn boolean(
        object: &Self::Shape,
        tool: &Self::Shape,
        operation: Boolean,
    ) -> Result<Self::Shape, String> {
        let operation = match operation {
            Boolean::Cut => gridfinity_brep::occt_api::Boolean::Cut,
            Boolean::Fuse => gridfinity_brep::occt_api::Boolean::Fuse,
            Boolean::Common => gridfinity_brep::occt_api::Boolean::Common,
        };
        object.boolean(tool, operation)
    }

    fn cut_half_space(
        shape: &Self::Shape,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> Result<Self::Shape, String> {
        shape.cut_half_space(origin, normal)
    }

    fn fillet(
        shape: &Self::Shape,
        edges: &[FilletEdge],
        tolerance: f64,
    ) -> Result<Self::Shape, String> {
        let edges: Vec<_> = edges
            .iter()
            .map(|edge| gridfinity_brep::occt_api::FilletEdge {
                midpoint: edge.midpoint,
                radius: edge.radius,
            })
            .collect();
        shape.fillet(&edges, tolerance)
    }

    fn bounds(shape: &Self::Shape) -> Result<Bounds, String> {
        shape.bounds().map(|bounds| Bounds {
            min: bounds.min,
            max: bounds.max,
        })
    }

    fn volume(shape: &Self::Shape) -> Result<f64, String> {
        shape.volume()
    }
    fn shell_volumes(shape: &Self::Shape) -> Result<Vec<f64>, String> {
        shape.shell_volumes()
    }
    fn is_valid(shape: &Self::Shape) -> Result<bool, String> {
        shape.is_valid()
    }
}

/// Open CASCADE, behind the `occt` feature. Without it every operation
/// refuses with the same message rather than failing to link.
pub enum OcctFeatures {}

impl FeatureKernel for OcctFeatures {
    type Shape = gridfinity_occt::Shape;
    const NAME: &'static str = "occt";

    fn prism(profile: &Profile, z: f64, dz: f64) -> Result<Self::Shape, String> {
        gridfinity_occt::Shape::prism(&occt_profile(profile), z, dz)
            .map_err(|error| error.to_string())
    }

    fn loft(sections: &[(Profile, f64)]) -> Result<Self::Shape, String> {
        let profiles: Vec<_> = sections
            .iter()
            .map(|(profile, _)| occt_profile(profile))
            .collect();
        let borrowed: Vec<_> = profiles
            .iter()
            .zip(sections)
            .map(|(profile, (_, z))| (profile, *z))
            .collect();
        gridfinity_occt::Shape::loft(&borrowed).map_err(|error| error.to_string())
    }

    fn boolean(
        object: &Self::Shape,
        tool: &Self::Shape,
        operation: Boolean,
    ) -> Result<Self::Shape, String> {
        let operation = match operation {
            Boolean::Cut => gridfinity_occt::Boolean::Cut,
            Boolean::Fuse => gridfinity_occt::Boolean::Fuse,
            Boolean::Common => gridfinity_occt::Boolean::Common,
        };
        object
            .boolean(tool, operation)
            .map_err(|error| error.to_string())
    }

    fn cut_half_space(
        shape: &Self::Shape,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> Result<Self::Shape, String> {
        shape
            .cut_half_space(origin, normal)
            .map_err(|error| error.to_string())
    }

    fn fillet(
        shape: &Self::Shape,
        edges: &[FilletEdge],
        tolerance: f64,
    ) -> Result<Self::Shape, String> {
        let edges: Vec<_> = edges
            .iter()
            .map(|edge| gridfinity_occt::FilletEdge {
                midpoint: edge.midpoint,
                radius: edge.radius,
            })
            .collect();
        shape
            .fillet(&edges, tolerance)
            .map_err(|error| error.to_string())
    }

    fn bounds(shape: &Self::Shape) -> Result<Bounds, String> {
        shape
            .bounds()
            .map(|bounds| Bounds {
                min: bounds.min,
                max: bounds.max,
            })
            .map_err(|error| error.to_string())
    }

    fn volume(shape: &Self::Shape) -> Result<f64, String> {
        shape.volume().map_err(|error| error.to_string())
    }
    fn shell_volumes(shape: &Self::Shape) -> Result<Vec<f64>, String> {
        shape.shell_volumes().map_err(|error| error.to_string())
    }
    fn is_valid(shape: &Self::Shape) -> Result<bool, String> {
        shape.is_valid().map_err(|error| error.to_string())
    }
}

fn occt_profile(profile: &Profile) -> gridfinity_occt::Profile {
    gridfinity_occt::Profile {
        loops: profile
            .iter()
            .map(|one| {
                one.iter()
                    .map(|segment| match *segment {
                        Seg::Line { a, b } => gridfinity_occt::Seg::Line {
                            a: [a.x, a.y],
                            b: [b.x, b.y],
                        },
                        Seg::Arc {
                            a,
                            b,
                            center,
                            radius,
                            a0,
                            a1,
                        } => gridfinity_occt::Seg::Arc {
                            a: [a.x, a.y],
                            b: [b.x, b.y],
                            center: [center.x, center.y],
                            radius,
                            a0,
                            a1,
                        },
                    })
                    .collect()
            })
            .collect(),
    }
}

pub type OcctBinPiece = gridfinity_model::gridfinity::BinPiece<gridfinity_occt::Shape>;
pub type AnalyticBinPiece = gridfinity_model::gridfinity::BinPiece<gridfinity_brep::Shape>;

/// Builds the whole model through Open CASCADE.
pub fn try_build_occt(
    params: &gridfinity_model::Params,
) -> Result<gridfinity_occt::Shape, ModelError> {
    gridfinity_model::gridfinity::try_build_features::<OcctFeatures>(params)
}

/// Builds the whole model through the analytic kernel.
pub fn try_build_analytic(
    params: &gridfinity_model::Params,
) -> Result<gridfinity_brep::Shape, ModelError> {
    gridfinity_model::gridfinity::try_build_features::<AnalyticFeatures>(params)
}

/// Builds every printable piece through Open CASCADE.
pub fn try_build_pieces_occt(
    params: &gridfinity_model::Params,
) -> Result<Vec<OcctBinPiece>, ModelError> {
    gridfinity_model::gridfinity::try_build_pieces_features::<OcctFeatures>(params)
}

/// Builds every printable piece through the analytic kernel.
pub fn try_build_pieces_analytic(
    params: &gridfinity_model::Params,
) -> Result<Vec<AnalyticBinPiece>, ModelError> {
    gridfinity_model::gridfinity::try_build_pieces_features::<AnalyticFeatures>(params)
}

/// Builds one sub-bin insert through Open CASCADE.
pub fn build_subbin_occt(
    spec: &gridfinity_model::subbin::SubbinSpec,
) -> Result<gridfinity_occt::Shape, ModelError> {
    gridfinity_model::subbin::build_subbin_features::<OcctFeatures>(spec)
}

/// Builds one sub-bin insert through the analytic kernel.
pub fn build_subbin_analytic(
    spec: &gridfinity_model::subbin::SubbinSpec,
) -> Result<gridfinity_brep::Shape, ModelError> {
    gridfinity_model::subbin::build_subbin_features::<AnalyticFeatures>(spec)
}
