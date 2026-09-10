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
//! use gridfinity_model_backends::{AnalyticFeatures, FeatureKernel};
//!
//! let params = Params::rect(2, 1);
//! let shape = gridfinity_model_backends::try_build_analytic(&params)?;
//! assert!(AnalyticFeatures::volume(&shape)? > 0.0);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

pub mod agree;

use gridfinity_model::program::{
    Boolean, Bounds, EdgeSelector, Operation, Profile, Program, ShapeId, Validation,
};
use gridfinity_model::{ModelError, Stage};
use gridfinity_sketch::math::Vec2;
use gridfinity_sketch::region2d::point_seg_distance;
use gridfinity_sketch::sketch::Seg;

const THROUGH_CLEARANCE: f64 = 1.0;

/// The concrete operations needed to execute a `gridfinity-model` program.
pub trait FeatureKernel {
    type Shape;
    const NAME: &'static str;

    fn prism(profile: &Profile, z: f64, dz: f64) -> Result<Self::Shape, String>;
    fn loft(sections: &[(Profile, f64)]) -> Result<Self::Shape, String>;
    fn boolean(
        object: &Self::Shape,
        tool: &Self::Shape,
        operation: Boolean,
    ) -> Result<Self::Shape, String>;
    fn cut_half_space(
        shape: &Self::Shape,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> Result<Self::Shape, String>;
    fn edge_midpoints(shape: &Self::Shape) -> Result<Vec<[f64; 3]>, String>;
    fn fillet(
        shape: &Self::Shape,
        edge_midpoints: &[[f64; 3]],
        radius: f64,
        tolerance: f64,
    ) -> Result<Self::Shape, String>;
    fn bounds(shape: &Self::Shape) -> Result<Bounds, String>;
    fn volume(shape: &Self::Shape) -> Result<f64, String>;
    fn shell_volumes(shape: &Self::Shape) -> Result<Vec<f64>, String>;
    fn is_valid(shape: &Self::Shape) -> Result<bool, String>;
}

fn backend<T>(result: Result<T, String>, stage: Stage, what: &str) -> Result<T, ModelError> {
    result.map_err(|detail| ModelError::new(stage, what, detail))
}

fn malformed(detail: impl Into<String>) -> ModelError {
    ModelError::new(Stage::Validation, "the construction program", detail)
}

fn select_edges<K: FeatureKernel>(
    shape: &K::Shape,
    selector: &EdgeSelector,
    tolerance: f64,
    what: &str,
) -> Result<Vec<[f64; 3]>, ModelError> {
    let candidates = backend(K::edge_midpoints(shape), Stage::Fillet, what)?;
    let selected: Vec<_> = match selector {
        EdgeSelector::CavityFloor { boundary, plane } => {
            let [nx, ny, nz] = plane.normal;
            let length = (nx * nx + ny * ny + nz * nz).sqrt();
            if !length.is_finite() || length <= f64::EPSILON {
                return Err(malformed("a fillet selector has no floor-plane normal"));
            }
            candidates
                .into_iter()
                .filter(|point| {
                    let distance = ((point[0] - plane.origin[0]) * nx
                        + (point[1] - plane.origin[1]) * ny
                        + (point[2] - plane.origin[2]) * nz)
                        .abs()
                        / length;
                    let xy = Vec2::new(point[0], point[1]);
                    distance <= tolerance
                        && boundary
                            .iter()
                            .any(|segment| point_seg_distance(xy, segment) <= tolerance)
                })
                .collect()
        }
    };
    if selected.is_empty() {
        return Err(ModelError::new(
            Stage::Fillet,
            what,
            "the semantic selector matched no edges",
        ));
    }
    Ok(selected)
}

/// Executes an inspectable model program through `K` and returns its outputs.
pub fn execute_program<K: FeatureKernel>(
    program: &Program,
    inputs: &[&K::Shape],
) -> Result<Vec<K::Shape>, ModelError> {
    enum Slot<'a, S> {
        Borrowed(&'a S),
        Owned(S),
    }
    impl<'a, S> Slot<'a, S> {
        fn get(&self) -> &S {
            match self {
                Self::Borrowed(v) => v,
                Self::Owned(v) => v,
            }
        }
    }
    fn shape_at<'a, S>(slots: &'a [Slot<'a, S>], id: ShapeId) -> Result<&'a S, ModelError> {
        slots.get(id.0).map(Slot::get).ok_or_else(|| {
            malformed(format!(
                "operation {} refers to unavailable shape {}",
                slots.len(),
                id.0
            ))
        })
    }

    if inputs.len() != program.input_count {
        return Err(malformed(format!(
            "expected {} input shape(s), got {}",
            program.input_count,
            inputs.len()
        )));
    }
    let mut slots: Vec<Slot<'_, K::Shape>> = Vec::with_capacity(program.operations.len());
    for operation in &program.operations {
        if let Operation::Input { index } = operation {
            let input = inputs
                .get(*index)
                .ok_or_else(|| malformed(format!("input {index} is unavailable")))?;
            slots.push(Slot::Borrowed(*input));
            continue;
        }
        let made = match operation {
            Operation::Input { .. } => unreachable!(),
            Operation::Prism {
                profile,
                z,
                dz,
                what,
            } => backend(K::prism(profile, *z, *dz), Stage::Extrude, what)?,
            Operation::ExtrudeThrough {
                profile,
                target,
                what,
            } => {
                let bounds = backend(
                    K::bounds(shape_at(&slots, *target)?),
                    Stage::Validation,
                    what,
                )?;
                backend(
                    K::prism(
                        profile,
                        bounds.min[2] - THROUGH_CLEARANCE,
                        bounds.max[2] - bounds.min[2] + 2.0 * THROUGH_CLEARANCE,
                    ),
                    Stage::Extrude,
                    what,
                )?
            }
            Operation::Loft { sections, what } => backend(K::loft(sections), Stage::Loft, what)?,
            Operation::Boolean {
                object,
                tool,
                operation,
                what,
            } => backend(
                K::boolean(
                    shape_at(&slots, *object)?,
                    shape_at(&slots, *tool)?,
                    *operation,
                ),
                Stage::Boolean,
                what,
            )?,
            Operation::CutHalfSpace {
                shape: input,
                origin,
                normal,
                what,
            } => backend(
                K::cut_half_space(shape_at(&slots, *input)?, *origin, *normal),
                Stage::Boolean,
                what,
            )?,
            Operation::Fillet {
                shape: input,
                selector,
                radius,
                tolerance,
                what,
            } => {
                let shape = shape_at(&slots, *input)?;
                let edges = select_edges::<K>(shape, selector, *tolerance, what)?;
                backend(
                    K::fillet(shape, &edges, *radius, *tolerance),
                    Stage::Fillet,
                    what,
                )?
            }
        };
        slots.push(Slot::Owned(made));
    }

    for validation in &program.validations {
        match validation {
            Validation::Valid { shape: id, what } => {
                if !backend(K::is_valid(shape_at(&slots, *id)?), Stage::Validation, what)? {
                    return Err(ModelError::new(
                        Stage::Validation,
                        what,
                        format!("{} built an invalid body", K::NAME),
                    ));
                }
            }
            Validation::PositiveShells {
                shape: id,
                count,
                what,
            } => {
                let volumes = backend(
                    K::shell_volumes(shape_at(&slots, *id)?),
                    Stage::Validation,
                    what,
                )?;
                if volumes.len() != *count || volumes.iter().any(|volume| *volume <= 0.0) {
                    return Err(ModelError::new(
                        Stage::Validation,
                        what,
                        format!("expected {count} positive material shell(s), got {volumes:?}"),
                    ));
                }
            }
            Validation::Bounds {
                shape: id,
                expected,
                tolerance,
                what,
            } => {
                let actual = backend(K::bounds(shape_at(&slots, *id)?), Stage::Validation, what)?;
                if !(0..3).all(|i| {
                    (actual.min[i] - expected.min[i]).abs() < *tolerance
                        && (actual.max[i] - expected.max[i]).abs() < *tolerance
                }) {
                    return Err(ModelError::new(
                        Stage::Validation,
                        what,
                        format!("bounds {actual:?} do not equal {expected:?}"),
                    ));
                }
            }
        }
    }

    let mut owned: Vec<Option<K::Shape>> = slots
        .into_iter()
        .map(|slot| match slot {
            Slot::Owned(shape) => Some(shape),
            Slot::Borrowed(_) => None,
        })
        .collect();
    program
        .outputs
        .iter()
        .map(|id| {
            owned.get_mut(id.0).and_then(Option::take).ok_or_else(|| {
                malformed(format!("output shape {} is unavailable or repeated", id.0))
            })
        })
        .collect()
}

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

    fn edge_midpoints(shape: &Self::Shape) -> Result<Vec<[f64; 3]>, String> {
        shape.edge_midpoints()
    }

    fn fillet(
        shape: &Self::Shape,
        edge_midpoints: &[[f64; 3]],
        radius: f64,
        tolerance: f64,
    ) -> Result<Self::Shape, String> {
        let edges: Vec<_> = edge_midpoints
            .iter()
            .map(|midpoint| gridfinity_brep::occt_api::FilletEdge {
                midpoint: *midpoint,
                radius,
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

    fn edge_midpoints(shape: &Self::Shape) -> Result<Vec<[f64; 3]>, String> {
        shape.edge_midpoints().map_err(|error| error.to_string())
    }

    fn fillet(
        shape: &Self::Shape,
        edge_midpoints: &[[f64; 3]],
        radius: f64,
        tolerance: f64,
    ) -> Result<Self::Shape, String> {
        let edges: Vec<_> = edge_midpoints
            .iter()
            .map(|midpoint| gridfinity_occt::FilletEdge {
                midpoint: *midpoint,
                radius,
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

/// A kernel that can also mesh its bodies.
///
/// [`FeatureKernel`] stops at the five build operations, because a Gridfinity
/// body is stated in those alone. A preview and an STL need triangles as well,
/// and both kernels already mesh by linear deflection through the same
/// `Shape::tessellate` boundary -- this trait is that one extra operation, kept
/// out of the model's vocabulary and in the crate where both kernels are in
/// scope.
pub trait MeshKernel: FeatureKernel {
    /// Non-indexed `[position, normal]` `f32` vertices, six per triangle
    /// corner: the stride-6 kernel buffer `gridfinity-render` reads.
    fn render_buffer(shape: &Self::Shape, deflection: f64) -> Result<Vec<f32>, String>;

    /// This body as a binary STL, with the triangle count that went into it.
    fn stl_binary(shape: &Self::Shape, deflection: f64) -> Result<(Vec<u8>, usize), String>;
}

impl MeshKernel for AnalyticFeatures {
    fn render_buffer(shape: &Self::Shape, deflection: f64) -> Result<Vec<f32>, String> {
        Ok(shape.tessellate(deflection)?.flat_vertices())
    }

    fn stl_binary(shape: &Self::Shape, deflection: f64) -> Result<(Vec<u8>, usize), String> {
        let mesh = shape.tessellate(deflection)?;
        Ok((mesh.to_stl_binary(), mesh.tri_count()))
    }
}

impl MeshKernel for OcctFeatures {
    fn render_buffer(shape: &Self::Shape, deflection: f64) -> Result<Vec<f32>, String> {
        shape
            .tessellate(deflection)
            .map(|mesh| mesh.render_buffer())
            .map_err(|error| error.to_string())
    }

    fn stl_binary(shape: &Self::Shape, deflection: f64) -> Result<(Vec<u8>, usize), String> {
        let mesh = shape.tessellate(deflection).map_err(|e| e.to_string())?;
        Ok((mesh.to_stl_binary(), mesh.tri_count()))
    }
}

/// States one test once and runs it against **both** kernels.
///
/// A test that builds a Gridfinity body is a test about the model's feature
/// program, not about one backend, so it has to hold on both -- that is the
/// whole claim `gridfinity-model`'s kernel-neutrality makes, and a test that
/// only ever ran on Open CASCADE never checked it. Write:
///
/// ```ignore
/// both_kernels! {
///     fn a_default_bin_is_one_material_shell<K>() {
///         let bin = gridfinity_model_backends::try_build::<K>(&Params::default()).unwrap();
///         assert_eq!(K::shell_volumes(&bin).unwrap().len(), 1);
///     }
/// }
/// ```
///
/// and get `a_default_bin_is_one_material_shell::analytic` and
/// `::occt`. The OCCT half is compiled only where OCCT is actually linked --
/// unlinked, its stub `Shape` refuses every operation and the test would be
/// reporting that refusal rather than anything about the model. That build
/// configuration is the *only* permitted asymmetry: a kernel that is linked and
/// disagrees must fail out loud, never be gated away.
#[macro_export]
macro_rules! both_kernels {
    ($(
        $(#[$meta:meta])*
        fn $name:ident<$k:ident>() $body:block
    )*) => {$(
        $(#[$meta])*
        mod $name {
            #[allow(unused_imports)]
            use super::*;

            fn case<$k: $crate::MeshKernel>() $body

            #[test]
            fn analytic() {
                case::<$crate::AnalyticFeatures>()
            }

            #[cfg(feature = "occt")]
            #[test]
            fn occt() {
                case::<$crate::OcctFeatures>()
            }
        }
    )*};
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

fn one<S>(mut shapes: Vec<S>) -> Result<S, ModelError> {
    if shapes.len() != 1 {
        return Err(malformed(format!(
            "expected one program output, got {}",
            shapes.len()
        )));
    }
    Ok(shapes.remove(0))
}

/// Plans and executes a complete model through `K`.
pub fn try_build<K: FeatureKernel>(
    params: &gridfinity_model::Params,
) -> Result<K::Shape, ModelError> {
    one(execute_program::<K>(
        &gridfinity_model::gridfinity::plan(params)?,
        &[],
    )?)
}

/// Plans and executes every printable piece through `K`.
pub fn try_build_pieces<K: FeatureKernel>(
    params: &gridfinity_model::Params,
) -> Result<Vec<gridfinity_model::gridfinity::BinPiece<K::Shape>>, ModelError> {
    let planned = gridfinity_model::gridfinity::plan_pieces(params)?;
    let shapes = execute_program::<K>(&planned.program, &[])?;
    if shapes.len() != planned.pieces.len() {
        return Err(malformed(format!(
            "piece program produced {} shape(s) for {} piece record(s)",
            shapes.len(),
            planned.pieces.len()
        )));
    }
    Ok(planned
        .pieces
        .into_iter()
        .zip(shapes)
        .map(|(piece, solid)| gridfinity_model::gridfinity::BinPiece {
            name: piece.name,
            bin: piece.bin,
            piece: piece.piece,
            piece_count: piece.piece_count,
            col: piece.col,
            row: piece.row,
            solid,
        })
        .collect())
}

/// Plans and executes one sub-bin insert through `K`.
pub fn build_subbin<K: FeatureKernel>(
    spec: &gridfinity_model::subbin::SubbinSpec,
) -> Result<K::Shape, ModelError> {
    one(execute_program::<K>(
        &gridfinity_model::subbin::plan(spec)?,
        &[],
    )?)
}

/// Plans and executes a cell-region carve against an existing body.
pub fn carve_to_cells<K: FeatureKernel>(
    whole: &K::Shape,
    pitch: f64,
    bin_cells: &[gridfinity_model::layout::GridCell],
    piece_cells: &[gridfinity_model::layout::GridCell],
) -> Result<K::Shape, ModelError> {
    let program = gridfinity_model::gridfinity::plan_carve_to_cells(pitch, bin_cells, piece_cells)?;
    one(execute_program::<K>(&program, &[whole])?)
}

/// Builds the whole model through Open CASCADE.
pub fn try_build_occt(
    params: &gridfinity_model::Params,
) -> Result<gridfinity_occt::Shape, ModelError> {
    try_build::<OcctFeatures>(params)
}

/// Builds the whole model through the analytic kernel.
pub fn try_build_analytic(
    params: &gridfinity_model::Params,
) -> Result<gridfinity_brep::Shape, ModelError> {
    try_build::<AnalyticFeatures>(params)
}

/// Builds every printable piece through Open CASCADE.
pub fn try_build_pieces_occt(
    params: &gridfinity_model::Params,
) -> Result<Vec<OcctBinPiece>, ModelError> {
    try_build_pieces::<OcctFeatures>(params)
}

/// Builds every printable piece through the analytic kernel.
pub fn try_build_pieces_analytic(
    params: &gridfinity_model::Params,
) -> Result<Vec<AnalyticBinPiece>, ModelError> {
    try_build_pieces::<AnalyticFeatures>(params)
}

/// Builds one sub-bin insert through Open CASCADE.
pub fn build_subbin_occt(
    spec: &gridfinity_model::subbin::SubbinSpec,
) -> Result<gridfinity_occt::Shape, ModelError> {
    build_subbin::<OcctFeatures>(spec)
}

/// Builds one sub-bin insert through the analytic kernel.
pub fn build_subbin_analytic(
    spec: &gridfinity_model::subbin::SubbinSpec,
) -> Result<gridfinity_brep::Shape, ModelError> {
    build_subbin::<AnalyticFeatures>(spec)
}
