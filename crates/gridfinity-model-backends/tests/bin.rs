//! What a built bin body is, checked through the OCCT backend.
//!
//! These state model behaviour -- a divider leaves material, a fastener recess
//! removes it, a slope changes the cavity and not the outside -- rather than
//! kernel behaviour, so they read only the public `FeatureKernel` queries and
//! would hold for any backend that implements them.

use gridfinity_model::gridfinity::{
    self, BinPiece, BinSlope, InnerWall, LogicalBin, Mode, Params, Pocket, SlopeDir,
};
use gridfinity_model::kernel::FeatureKernel;
use gridfinity_model::layout::{Axis, GridCell, GridEdge, Orientation, SplitLine};
use gridfinity_model_backends::OcctFeatures as K;

type Shape = <K as FeatureKernel>::Shape;

fn build(p: &Params) -> Result<Shape, gridfinity_model::ModelError> {
    gridfinity::try_build_features::<K>(p)
}

fn pieces(p: &Params) -> Result<Vec<BinPiece<Shape>>, gridfinity_model::ModelError> {
    gridfinity::try_build_pieces_features::<K>(p)
}

fn volume(shape: &Shape) -> f64 {
    K::volume(shape).expect("volume")
}

#[test]
fn default_bin_is_a_valid_body_with_one_material_shell() {
    let p = Params::default();
    let bin = build(&p).expect("the backend builds the default bin");
    let shells = K::shell_volumes(&bin).expect("shell volumes");
    assert_eq!(shells.len(), 1, "the default bin is one printable body");
    assert!(shells[0] > 0.0, "the default bin shell encloses material");
    let bounds = K::bounds(&bin).expect("bounds");
    assert!(
        (bounds.max[0] - bounds.min[0] - 83.5).abs() < 4e-7
            && (bounds.max[1] - bounds.min[1] - 83.5).abs() < 4e-7
            && bounds.min[2].abs() < 2e-7
            && (bounds.max[2] - p.total_height()).abs() < 2e-7,
        "the default bin occupies its declared box, got {bounds:?}"
    );
}

#[test]
fn dividers_add_material_between_compartments() {
    let plain = Params::rect(2, 1);
    let divided = Params {
        divider_edges: vec![GridEdge {
            x: 1,
            y: 0,
            orientation: Orientation::V,
        }],
        ..plain.clone()
    };
    let a = build(&plain).expect("plain bin");
    let b = build(&divided).expect("divided bin");
    assert!(
        volume(&b) > volume(&a),
        "a divider leaves material standing between the two cavities"
    );
}

#[test]
fn fastener_recesses_remove_material_from_the_pegs() {
    let plain = Params::rect(1, 1);
    let holed = Params {
        magnet_holes: true,
        screw_holes: true,
        ..plain.clone()
    };
    let a = build(&plain).expect("plain bin");
    let b = build(&holed).expect("holed bin");
    assert!(
        volume(&b) < volume(&a),
        "fastener recesses subtract material from a peg"
    );
}

#[test]
fn stated_pockets_leave_everything_else_as_material() {
    let walked = Params::rect(2, 1);
    let pocketed = Params {
        bins: vec![LogicalBin {
            cells: walked.bins[0].cells.clone(),
            pockets: vec![Pocket {
                x: 10.0,
                y: 10.0,
                width: 20.0,
                depth: 20.0,
            }],
            ..Default::default()
        }],
        ..walked.clone()
    };
    let a = build(&walked).expect("walked cavity");
    let b = build(&pocketed).expect("stated pocket");
    assert!(
        volume(&b) > volume(&a),
        "a small stated pocket leaves more surrounding material than a cell-wide cavity"
    );
}

#[test]
fn full_and_partial_free_form_walls_add_material() {
    let plain = Params::rect(2, 2);
    let walled = Params {
        inner_walls: vec![
            InnerWall {
                x1: 42.0,
                y1: 12.0,
                x2: 42.0,
                y2: 72.0,
                width: 2.0,
                height: None,
            },
            InnerWall {
                x1: 12.0,
                y1: 42.0,
                x2: 72.0,
                y2: 42.0,
                width: 2.0,
                height: Some(6.0),
            },
        ],
        ..plain.clone()
    };
    let a = build(&plain).expect("plain bin");
    let b = build(&walled).expect("walled bin");
    assert!(
        volume(&b) > volume(&a),
        "full- and partial-height walls add material inside the cavity"
    );
    assert!(
        K::is_valid(&b).expect("validity"),
        "the walled bin is valid"
    );
}

#[test]
fn a_wall_opening_removes_material_and_keeps_one_valid_shell() {
    let closed = Params::rect(1, 1);
    let opened = Params {
        open_edges: vec![GridEdge {
            x: 0,
            y: 0,
            orientation: Orientation::H,
        }],
        ..closed.clone()
    };
    let a = build(&closed).expect("closed bin");
    let b = build(&opened).expect("opened bin");
    assert!(
        volume(&b) < volume(&a),
        "opening a perimeter wall removes material"
    );
    let shells = K::shell_volumes(&b).expect("shell volumes");
    assert_eq!(shells.len(), 1, "the opened bin remains one body");
    assert!(shells[0] > 0.0, "its shell still encloses material");
}

#[test]
fn a_slope_raises_the_floor_without_changing_the_outer_box() {
    let flat = Params::rect(2, 1);
    let sloped = Params {
        bins: vec![LogicalBin {
            cells: flat.bins[0].cells.clone(),
            slope: Some(BinSlope {
                angle_deg: 15.0,
                dir: SlopeDir::PlusX,
            }),
            ..Default::default()
        }],
        ..flat.clone()
    };
    let a = build(&flat).expect("flat bin");
    let b = build(&sloped).expect("sloped bin");
    assert!(
        volume(&b) > volume(&a),
        "raising the cavity floor adds the ramp wedge to the bin"
    );
    let flat_bounds = K::bounds(&a).expect("flat bounds");
    let slope_bounds = K::bounds(&b).expect("sloped bounds");
    assert!(
        flat_bounds
            .min
            .iter()
            .chain(&flat_bounds.max)
            .zip(slope_bounds.min.iter().chain(&slope_bounds.max))
            .all(|(flat, sloped)| (flat - sloped).abs() < 1e-6),
        "the ramp changes the cavity and not the outside: {flat_bounds:?} against {slope_bounds:?}"
    );
}

#[test]
fn bin_piece_prisms_conserve_the_whole_body() {
    let p = Params {
        bins: vec![LogicalBin {
            cells: vec![GridCell { x: 0, y: 0 }, GridCell { x: 1, y: 0 }],
            split_lines: vec![SplitLine {
                axis: Axis::X,
                index: 1,
            }],
            ..Default::default()
        }],
        ..Default::default()
    };
    let whole = build(&p).expect("whole bin");
    let parts = pieces(&p).expect("bin pieces");
    assert_eq!(parts.len(), 2, "one split line makes two pieces");
    let sum: f64 = parts.iter().map(|piece| volume(&piece.solid)).sum();
    let whole = volume(&whole);
    assert!(
        (sum - whole).abs() < whole * 1e-9,
        "the pieces hold {sum} mm3 of the whole body's {whole} mm3"
    );
}

#[test]
fn baseplate_piece_prisms_keep_the_outer_flange() {
    let p = Params {
        mode: Mode::Baseplate,
        plate_margin_x: 12.0,
        bins: vec![LogicalBin {
            cells: vec![GridCell { x: 0, y: 0 }, GridCell { x: 1, y: 0 }],
            split_lines: vec![SplitLine {
                axis: Axis::X,
                index: 1,
            }],
            ..Default::default()
        }],
        ..Default::default()
    };
    let whole = build(&p).expect("whole plate");
    let parts = pieces(&p).expect("plate pieces");
    assert_eq!(parts.len(), 2, "one split line makes two plate pieces");
    let sum: f64 = parts.iter().map(|piece| volume(&piece.solid)).sum();
    let whole = volume(&whole);
    assert!(
        (sum - whole).abs() < whole * 1e-9,
        "the flanged pieces hold {sum} mm3 of the plate's {whole} mm3"
    );
}
