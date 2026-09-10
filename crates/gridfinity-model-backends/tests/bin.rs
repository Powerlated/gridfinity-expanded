//! What a built bin body is, checked through **both** backends.
//!
//! These state model behaviour -- a divider leaves material, a fastener recess
//! removes it, a slope changes the cavity and not the outside -- rather than
//! kernel behaviour, so they read only the public `FeatureKernel` queries and
//! must hold for every backend that implements them. `both_kernels!` is what
//! holds them to that: each one runs once as `::analytic` and once as `::occt`.

use gridfinity_model::gridfinity::{
    BinPiece, BinSlope, InnerWall, LogicalBin, Mode, Params, Pocket, SlopeDir,
};
use gridfinity_model::layout::{Axis, GridCell, GridEdge, Orientation, SplitLine};
use gridfinity_model_backends::FeatureKernel;
use gridfinity_model_backends::both_kernels;

fn build<K: FeatureKernel>(p: &Params) -> Result<K::Shape, gridfinity_model::ModelError> {
    gridfinity_model_backends::try_build::<K>(p)
}

fn pieces<K: FeatureKernel>(
    p: &Params,
) -> Result<Vec<BinPiece<K::Shape>>, gridfinity_model::ModelError> {
    gridfinity_model_backends::try_build_pieces::<K>(p)
}

fn volume<K: FeatureKernel>(shape: &K::Shape) -> f64 {
    K::volume(shape).expect("volume")
}

both_kernels! {
        fn default_bin_is_a_valid_body_with_one_material_shell<K>() {
            let p = Params::default();
            let bin = build::<K>(&p).expect("the backend builds the default bin");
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

        fn dividers_add_material_between_compartments<K>() {
            let plain = Params::rect(2, 1);
            let divided = Params {
                divider_edges: vec![GridEdge {
                    x: 1,
                    y: 0,
                    orientation: Orientation::V,
                }],
                ..plain.clone()
            };
            let a = build::<K>(&plain).expect("plain bin");
            let b = build::<K>(&divided).expect("divided bin");
            assert!(
                volume::<K>(&b) > volume::<K>(&a),
                "a divider leaves material standing between the two cavities"
            );
        }

        fn fastener_recesses_remove_material_from_the_pegs<K>() {
            let plain = Params::rect(1, 1);
            let holed = Params {
                magnet_holes: true,
                screw_holes: true,
                ..plain.clone()
            };
            let a = build::<K>(&plain).expect("plain bin");
            let b = build::<K>(&holed).expect("holed bin");
            assert!(
                volume::<K>(&b) < volume::<K>(&a),
                "fastener recesses subtract material from a peg"
            );
        }

        fn stated_pockets_leave_everything_else_as_material<K>() {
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
            let a = build::<K>(&walked).expect("walked cavity");
            let b = build::<K>(&pocketed).expect("stated pocket");
            assert!(
                volume::<K>(&b) > volume::<K>(&a),
                "a small stated pocket leaves more surrounding material than a cell-wide cavity"
            );
        }

        fn full_and_partial_free_form_walls_add_material<K>() {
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
            let a = build::<K>(&plain).expect("plain bin");
            let b = build::<K>(&walled).expect("walled bin");
            assert!(
                volume::<K>(&b) > volume::<K>(&a),
                "full- and partial-height walls add material inside the cavity"
            );
            assert!(
                K::is_valid(&b).expect("validity"),
                "the walled bin is valid"
            );
        }

        fn a_wall_opening_removes_material_and_keeps_one_valid_shell<K>() {
            let closed = Params::rect(1, 1);
            let opened = Params {
                open_edges: vec![GridEdge {
                    x: 0,
                    y: 0,
                    orientation: Orientation::H,
                }],
                ..closed.clone()
            };
            let a = build::<K>(&closed).expect("closed bin");
            let b = build::<K>(&opened).expect("opened bin");
            assert!(
                volume::<K>(&b) < volume::<K>(&a),
                "opening a perimeter wall removes material"
            );
            let shells = K::shell_volumes(&b).expect("shell volumes");
            assert_eq!(shells.len(), 1, "the opened bin remains one body");
            assert!(shells[0] > 0.0, "its shell still encloses material");
        }

        fn a_slope_raises_the_floor_without_changing_the_outer_box<K>() {
            let flat = Params::rect(2, 1);
            let sloped = Params {
                bins: vec![LogicalBin {
                    cells: flat.bins[0].cells.clone(),
                    slope: Some(BinSlope {
                        angle_deg: 10.0,
                        dir: SlopeDir::PlusX,
                    }),
                    ..Default::default()
                }],
                ..flat.clone()
            };
            let a = build::<K>(&flat).expect("flat bin");
            let b = build::<K>(&sloped).expect("sloped bin");
            assert!(
                volume::<K>(&b) > volume::<K>(&a),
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

        fn a_slope_taller_than_the_cavity_is_refused_instead_of_flattened<K>() {
            let mut params = Params::rect(2, 1);
            params.bins[0].slope = Some(BinSlope {
                angle_deg: 15.0,
                dir: SlopeDir::PlusX,
            });
            let error = build::<K>(&params)
                .err()
                .expect("15 degrees does not fit this cavity");
            assert_eq!(error.stage, gridfinity_model::Stage::InvalidParams);
            assert!(error.detail.contains("22.507"), "exact rise is reported: {error}");
        }

        fn bin_piece_prisms_conserve_the_whole_body<K>() {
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
            let whole = build::<K>(&p).expect("whole bin");
            let parts = pieces::<K>(&p).expect("bin pieces");
            assert_eq!(parts.len(), 2, "one split line makes two pieces");
            let sum: f64 = parts.iter().map(|piece| volume::<K>(&piece.solid)).sum();
            let whole = volume::<K>(&whole);
            assert!(
                (sum - whole).abs() < whole * 1e-9,
                "the pieces hold {sum} mm3 of the whole body's {whole} mm3"
            );
        }

        fn baseplate_piece_prisms_keep_the_outer_flange<K>() {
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
            let whole = build::<K>(&p).expect("whole plate");
            let parts = pieces::<K>(&p).expect("plate pieces");
            assert_eq!(parts.len(), 2, "one split line makes two plate pieces");
            let sum: f64 = parts.iter().map(|piece| volume::<K>(&piece.solid)).sum();
            let whole = volume::<K>(&whole);
            assert!(
                (sum - whole).abs() < whole * 1e-9,
                "the flanged pieces hold {sum} mm3 of the plate's {whole} mm3"
            );
        }
}
