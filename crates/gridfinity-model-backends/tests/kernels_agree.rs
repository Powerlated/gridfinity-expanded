//! The two kernels build the same body, not merely a passing one each.
//!
//! `both_kernels!` holds each backend to the same assertions separately. These
//! hold the two against *each other*: same `Params`, both kernels, and the
//! built geometry compared through the neutral queries. See
//! `gridfinity_model_backends::agree` for what is compared and why nothing is
//! tessellated.
//!
//! Comparing needs both kernels present, so the file is compiled only where
//! OCCT is linked -- the permitted asymmetry in `CLAUDE.md`. A fixture one
//! kernel refuses fails here as a refusal, named as such; the refusals
//! themselves are stated in `bin.rs` and `baseplate.rs`.

#![cfg(feature = "occt")]

use gridfinity_model::gridfinity::{
    BinSlope, InnerWall, LogicalBin, Mode, Params, Pocket, SlopeDir,
};
use gridfinity_model::layout::{GridCell, GridEdge, Orientation};
use gridfinity_model::subbin::SubbinSpec;
use gridfinity_model_backends::agree::{assert_params_agree, assert_subbin_agree};

#[test]
fn the_default_bin_is_the_same_body_either_way() {
    assert_params_agree("the default bin", &Params::default());
}

#[test]
fn a_one_cell_bin_is_the_same_body_either_way() {
    assert_params_agree("a one-cell bin", &Params::rect(1, 1));
}

#[test]
fn a_two_cell_bin_is_the_same_body_either_way() {
    assert_params_agree("a two-cell bin", &Params::rect(2, 1));
}

#[test]
fn a_taller_bin_is_the_same_body_either_way() {
    assert_params_agree(
        "a six-unit bin",
        &Params {
            height_units: 6,
            ..Params::rect(1, 1)
        },
    );
}

#[test]
fn a_divider_stands_in_the_same_place_either_way() {
    assert_params_agree(
        "a divided bin",
        &Params {
            divider_edges: vec![GridEdge {
                x: 1,
                y: 0,
                orientation: Orientation::V,
            }],
            ..Params::rect(2, 1)
        },
    );
}

#[test]
fn a_wall_opening_removes_the_same_material_either_way() {
    assert_params_agree(
        "a bin with an open wall",
        &Params {
            open_edges: vec![GridEdge {
                x: 0,
                y: 0,
                orientation: Orientation::H,
            }],
            ..Params::rect(1, 1)
        },
    );
}

#[test]
fn a_stated_pocket_is_the_same_cavity_either_way() {
    let base = Params::rect(2, 1);
    assert_params_agree(
        "a bin hollowed to one stated pocket",
        &Params {
            bins: vec![LogicalBin {
                cells: base.bins[0].cells.clone(),
                pockets: vec![Pocket {
                    x: 10.0,
                    y: 10.0,
                    width: 20.0,
                    depth: 20.0,
                }],
                ..Default::default()
            }],
            ..base
        },
    );
}

#[test]
fn a_sharp_floor_is_the_same_body_either_way() {
    assert_params_agree(
        "a bin with no floor blend",
        &Params {
            floor_fillet: 0.0,
            ..Params::rect(1, 1)
        },
    );
}

#[test]
fn fastener_recesses_remove_the_same_material_either_way() {
    assert_params_agree(
        "a bin with magnet and screw recesses",
        &Params {
            magnet_holes: true,
            screw_holes: true,
            ..Params::rect(1, 1)
        },
    );
}

#[test]
fn a_sloped_floor_is_the_same_ramp_either_way() {
    let base = Params::rect(2, 1);
    assert_params_agree(
        "a bin with a sloped floor",
        &Params {
            bins: vec![LogicalBin {
                cells: base.bins[0].cells.clone(),
                slope: Some(BinSlope {
                    angle_deg: 15.0,
                    dir: SlopeDir::PlusX,
                }),
                ..Default::default()
            }],
            ..base
        },
    );
}

#[test]
fn free_form_walls_stand_in_the_same_place_either_way() {
    assert_params_agree(
        "a bin with full- and partial-height inner walls",
        &Params {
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
            ..Params::rect(2, 2)
        },
    );
}

#[test]
fn one_baseplate_cell_is_the_same_plate_either_way() {
    assert_params_agree(
        "a one-cell baseplate",
        &Params {
            mode: Mode::Baseplate,
            ..Params::rect(1, 1)
        },
    );
}

#[test]
fn separated_baseplate_islands_are_the_same_plates_either_way() {
    assert_params_agree(
        "a baseplate of two separated islands",
        &Params {
            mode: Mode::Baseplate,
            bins: vec![LogicalBin {
                cells: vec![GridCell { x: 0, y: 0 }, GridCell { x: 2, y: 0 }],
                ..Default::default()
            }],
            ..Default::default()
        },
    );
}

#[test]
fn an_insert_is_the_same_body_either_way() {
    assert_subbin_agree(
        "a sub-bin insert",
        &SubbinSpec {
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
        },
    );
}
