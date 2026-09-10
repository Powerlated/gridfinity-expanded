//! Cases the analytic kernel refuses, built through Open CASCADE.
//!
//! Each `Params` below is a shrunk fuzz repro that `AnalyticFeatures` cannot
//! build. They are here because they build cleanly through `OcctFeatures`,
//! which is what separates a defect in this workspace's analytic BREP kernel
//! from a defect in the kernel-neutral construction program: the same feature
//! program, the same profiles, a different kernel, a sound body.

#![cfg(feature = "occt")]

use gridfinity_model::gridfinity::{InnerWall, LogicalBin, Params};
use gridfinity_model::layout::GridCell;
use gridfinity_model_backends::FeatureKernel;
use gridfinity_model_backends::{AnalyticFeatures, OcctFeatures};

/// `fuzz_inner_walls`: a wall island in a cavity, which the analytic
/// tessellator cannot tile as a three-loop face.
fn inner_wall_island() -> Params {
    Params {
        bins: vec![LogicalBin {
            cells: vec![GridCell { x: 0, y: 1 }, GridCell { x: 1, y: 1 }],
            ..Default::default()
        }],
        inner_walls: vec![InnerWall {
            x1: 24.0,
            y1: 59.0,
            x2: 41.0,
            y2: 49.0,
            width: 4.0,
            height: None,
        }],
        ..Params::default()
    }
}

#[test]
fn a_case_the_analytic_kernel_refuses_builds_soundly_through_occt() {
    let params = inner_wall_island();
    let built = gridfinity_model_backends::try_build::<OcctFeatures>(&params)
        .expect("OCCT builds the same feature program");
    assert!(
        OcctFeatures::is_valid(&built).expect("validity"),
        "the body OCCT builds from this program is sound"
    );
    let shells = OcctFeatures::shell_volumes(&built).expect("shells");
    assert_eq!(shells.len(), 1, "it is one printable body: {shells:?}");
    assert!(shells[0] > 0.0, "its shell encloses material");
}

/// Where the analytic failure actually is: the *build* succeeds, and it is
/// `gridfinity-brep`'s tessellator that cannot tile the resulting face -- the
/// cavity floor, which an inner-wall island makes a three-loop face.
///
/// This is the sharpest statement of the limitation: the construction program
/// is sound (OCCT builds it, and the analytic kernel accepts every feature
/// operation in it), and only the analytic mesher fails. If this test starts
/// failing, retire it along with the limitation it documents.
#[test]
fn the_analytic_limitation_is_in_tessellation_not_construction() {
    let params = inner_wall_island();
    let built = gridfinity_model_backends::try_build::<AnalyticFeatures>(&params)
        .expect("the analytic kernel accepts every operation in the program");
    assert!(
        AnalyticFeatures::is_valid(&built).expect("validity"),
        "and calls the body it built valid"
    );
    let solid = built.into_solid();
    let meshed = std::panic::catch_unwind(|| {
        gridfinity_brep::tess::tessellate(&solid, 6);
    });
    assert!(
        meshed.is_err(),
        "the analytic tessellator now meshes an inner-wall island; retire this test"
    );
}
