//! What a built baseplate is, checked through **both** backends.
//!
//! A baseplate is stated in the same kernel-neutral vocabulary a bin is, so
//! every case here runs once as `::analytic` and once as `::occt`.

use gridfinity_model::gridfinity::{LogicalBin, Mode, PEG_HEIGHT, Params};
use gridfinity_model::layout::GridCell;
use gridfinity_model_backends::FeatureKernel;
use gridfinity_model_backends::both_kernels;

fn build<K: FeatureKernel>(p: &Params) -> Result<K::Shape, gridfinity_model::ModelError> {
    gridfinity_model_backends::try_build::<K>(p)
}

both_kernels! {
        fn one_cell_is_one_valid_plate_with_one_open_socket<K>() {
            let p = Params {
                mode: Mode::Baseplate,
                ..Params::rect(1, 1)
            };
            let plate = build::<K>(&p).expect("the backend builds one plate cell");
            let bounds = K::bounds(&plate).expect("bounds");
            assert!(
                (bounds.min[0] + 1e-7).abs() < 2e-7
                    && (bounds.min[1] + 1e-7).abs() < 2e-7
                    && (bounds.min[2] + 1e-7).abs() < 2e-7
                    && (bounds.max[0] - (p.pitch + 1e-7)).abs() < 2e-7
                    && (bounds.max[1] - (p.pitch + 1e-7)).abs() < 2e-7
                    && (bounds.max[2] - (PEG_HEIGHT + 1e-7)).abs() < 2e-7,
                "one plate cell occupies its pitch square and peg height, got {bounds:?}"
            );
            let shells = K::shell_volumes(&plate).expect("shell volumes");
            assert_eq!(shells.len(), 1, "one cell is one plate island");
            assert!(shells[0] > 0.0, "the plate shell encloses material");
            assert!(
                K::volume(&plate).expect("volume") < p.pitch * p.pitch * PEG_HEIGHT,
                "the through socket removes material from the outline prism"
            );
        }

        fn separated_cell_islands_remain_two_printable_shells<K>() {
            let p = Params {
                mode: Mode::Baseplate,
                bins: vec![LogicalBin {
                    cells: vec![GridCell { x: 0, y: 0 }, GridCell { x: 2, y: 0 }],
                    ..Default::default()
                }],
                ..Default::default()
            };
            let plate = build::<K>(&p).expect("the backend builds both plate islands");
            let shells = K::shell_volumes(&plate).expect("shell volumes");
            assert_eq!(shells.len(), 2, "two separated cells are two plate islands");
            assert!(
                shells.iter().all(|volume| *volume > 0.0),
                "each island shell encloses material: {shells:?}"
            );
        }
}
