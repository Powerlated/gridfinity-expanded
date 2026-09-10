//! What a built sub-bin insert is.
//!
//! Everything stated in the kernel-neutral vocabulary runs through
//! `both_kernels!` and must hold on each. The two shape tests at the bottom
//! read `gridfinity-brep`'s own topology -- faces, surfaces, cylinder axes --
//! which no kernel-neutral query exposes, so they are analytic by construction
//! and say so. That is a limit of what the trait can ask, not a kernel excused
//! from a check.

use gridfinity_model::subbin::SubbinSpec;
use gridfinity_model::{ModelError, Stage};
use gridfinity_model_backends::FeatureKernel;
use gridfinity_model_backends::{AnalyticFeatures, both_kernels};
use gridfinity_sketch::math::Vec3;

fn build<K: FeatureKernel>(spec: &SubbinSpec) -> Result<K::Shape, ModelError> {
    gridfinity_model_backends::build_subbin::<K>(spec)
}

/// The same insert as a `gridfinity-brep` solid, for the topology tests only.
fn analytic_solid(spec: &SubbinSpec) -> gridfinity_brep::topo::Solid {
    gridfinity_model_backends::build_subbin::<AnalyticFeatures>(spec)
        .expect("the fixture is a buildable insert")
        .into_solid()
}

fn spec() -> SubbinSpec {
    SubbinSpec {
        x: 10.0,
        y: 20.0,
        z: 8.2,
        outer_width: 47.4,
        outer_depth: 126.4,
        interior_width: 45.0,
        interior_depth: 124.0,
        interior_height: 30.0,
        floor: 2.48,
        corner_r: 2.58,
        interior_corner_r: 2.58 - 1.2,
        chamfer: 2.48,
    }
}

both_kernels! {
        /// A built insert is sound and stands in the box it stated. `build_subbin`
        /// asserts both itself, so this is the fixture that exercises them.
        fn an_insert_is_a_sound_body_in_the_box_it_states<K>() {
            let s = spec();
            let built = build::<K>(&s).expect("the fixture is a buildable insert");
            assert!(
                K::is_valid(&built).expect("validity"),
                "an insert must be a valid body"
            );
            let shells = K::shell_volumes(&built).expect("shell volumes");
            assert_eq!(
                shells.len(),
                1,
                "an insert is one shell, which is what makes it one printable part"
            );
            assert!(shells[0] > 0.0, "its shell encloses material");
            let b = K::bounds(&built).expect("bounds");
            assert!(
                (b.min[2] - s.z).abs() < 1e-5 && (b.max[2] - s.top()).abs() < 1e-5,
                "an insert occupies its stated vertical extent, got {b:?}"
            );
        }

        /// A square-cornered interior is still buildable, and is what a run asking
        /// for no rounding gets.
        fn an_interior_may_be_left_square<K>() {
            let s = SubbinSpec {
                interior_corner_r: 0.0,
                ..spec()
            };
            build::<K>(&s).expect("a square interior is an interior");
        }

        /// An insert whose compartment has no floor blend builds the same body with
        /// no chamfer at all.
        fn an_unchamfered_insert_builds<K>() {
            let s = SubbinSpec {
                chamfer: 0.0,
                floor: 1.2,
                ..spec()
            };
            build::<K>(&s).expect("an insert with no chamfer is still an insert");
        }

        /// Every refusal is a statement about what was asked for, so each is reported
        /// against the spec rather than as a kernel failure, and names the part at
        /// fault in its detail. A refusal is the model's, so both kernels owe it.
        fn a_spec_that_describes_no_insert_is_refused<K>() {
            let thin = SubbinSpec {
                interior_width: 47.4,
                ..spec()
            };
            let Err(err) = build::<K>(&thin) else {
                panic!("an interior as wide as its box has no wall");
            };
            assert_eq!(err.stage, Stage::InvalidSubbin, "{err}");
            assert!(err.detail.contains("width wall"), "{err}");

            let deep = SubbinSpec {
                chamfer: 4.0,
                ..spec()
            };
            let Err(err) = build::<K>(&deep) else {
                panic!("a chamfer taller than the floor eats the wall");
            };
            assert_eq!(err.stage, Stage::InvalidSubbin, "{err}");
            assert!(err.detail.contains("chamfer"), "{err}");
        }
}

/// Analytic only: `FeatureKernel` exposes no face or surface query, so this
/// claim cannot be put to OCCT in the same words. See the module note.
///
/// The interior measures exactly the box it states: its corners are rounded
/// *within* that box, and its floor is a plane, so an object is held at its
/// stated size at every height and sinks into nothing.
#[test]
fn the_interior_is_the_box_it_states_with_rounded_corners_inside_it() {
    use gridfinity_brep::geom::Surface;
    let s = spec();
    let built = analytic_solid(&s);
    let floor_z = s.z + s.floor;
    let inside = |p: Vec3| {
        p.z >= floor_z - 1e-9
            && p.x >= s.x + s.walls().0 - 1e-9
            && p.x <= s.x + s.outer_width - s.walls().0 + 1e-9
            && p.y >= s.y + s.walls().1 - 1e-9
            && p.y <= s.y + s.outer_depth - s.walls().1 + 1e-9
    };
    let (mut planes, mut arcs) = (0, 0);
    let mut reach = (f64::INFINITY, f64::NEG_INFINITY);
    for fid in 0..built.faces.len() {
        let pts: Vec<Vec3> = built
            .outer_edges(fid)
            .iter()
            .map(|&(e, _)| built.verts[built.edges[e].v0].point)
            .collect();
        if !pts.iter().all(|p| inside(*p)) {
            continue;
        }
        match built.faces[fid].surface {
            Surface::Plane { .. } => planes += 1,
            Surface::Cylinder { radius, .. } => {
                assert!(
                    (radius - s.interior_corner_r).abs() < 1e-9,
                    "an interior corner is rounded to {radius} mm, not the {} mm stated",
                    s.interior_corner_r
                );
                arcs += 1;
            }
            other => panic!("an interior face is a {other:?}, not a wall or a corner"),
        }
        for p in &pts {
            reach = (reach.0.min(p.x), reach.1.max(p.x));
        }
    }
    assert_eq!(
        (planes, arcs),
        (5, 4),
        "the interior is a floor, four walls and four corner arcs"
    );
    let want = (s.x + s.walls().0, s.x + s.outer_width - s.walls().0);
    assert!(
        (reach.0 - want.0).abs() < 1e-9 && (reach.1 - want.1).abs() < 1e-9,
        "the rounded interior measures {reach:?} across, not the {want:?} it states"
    );
}

/// Analytic only, for the same reason as the test above.
///
/// The walls are a **constant width**, corners included: every interior
/// corner cylinder is coaxial with an outer one and smaller by exactly the
/// wall thickness.
///
/// That is the whole content of `interior_corner_r = corner_r - wall`, and
/// it is what a Gridfinity bin does *not* do -- its cavity radius is stated
/// independently of its outline, so the material at its corners is whatever
/// the two radii leave. Read off the built solid rather than the spec, so it
/// is the geometry that is checked and not the arithmetic that produced it.
#[test]
fn the_walls_are_one_thickness_all_the_way_round_the_corners() {
    use gridfinity_brep::geom::Surface;
    let s = spec();
    let built = analytic_solid(&s);
    let mut axes: Vec<(Vec3, f64)> = Vec::new();
    for face in &built.faces {
        if let Surface::Cylinder { base, radius, .. } = face.surface {
            axes.push((base, radius));
        }
    }
    let (wall, _) = s.walls();
    let mut paired = 0;
    for (centre, radius) in &axes {
        if (*radius - s.corner_r).abs() > 1e-9 {
            continue;
        }
        let inner = axes
            .iter()
            .find(|(c, r)| {
                (c.x - centre.x).abs() < 1e-9
                    && (c.y - centre.y).abs() < 1e-9
                    && (*r - s.interior_corner_r).abs() < 1e-9
            })
            .unwrap_or_else(|| {
                panic!(
                    "the outer corner at ({}, {}) has no interior corner on its own axis, so \
                     the wall there is not the {wall} mm it is everywhere else",
                    centre.x, centre.y
                )
            });
        assert!(
            (radius - inner.1 - wall).abs() < 1e-9,
            "a corner stands {} mm of material against {wall} mm runs",
            radius - inner.1
        );
        paired += 1;
    }
    assert_eq!(paired, 4, "an insert turns four corners");
}
