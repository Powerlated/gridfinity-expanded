//! Analytic feature instrumentation for integration tests; counts real fillet requests and completions.

use gridfinity_model::gridfinity::Params;
use gridfinity_model::program::{Boolean, Bounds, Profile};
use gridfinity_model_backends::{AnalyticFeatures as A, FeatureKernel};
use std::cell::Cell;

#[derive(Clone, Copy, Default)]
pub struct Blends {
    pub requested: usize,
    pub made: usize,
}

thread_local! {
    static BLENDS: Cell<Blends> = Cell::new(Blends::default());
}

pub enum Observed {}

impl FeatureKernel for Observed {
    type Shape = gridfinity_brep::Shape;
    const NAME: &'static str = A::NAME;

    /// Extrudes the supplied profile through the analytic backend.
    fn prism(profile: &Profile, z: f64, dz: f64) -> Result<Self::Shape, String> {
        A::prism(profile, z, dz)
    }
    /// Lofts the supplied sections through the analytic backend.
    fn loft(sections: &[(Profile, f64)]) -> Result<Self::Shape, String> {
        A::loft(sections)
    }
    /// Applies the requested analytic boolean to the two bodies.
    fn boolean(
        object: &Self::Shape,
        tool: &Self::Shape,
        operation: Boolean,
    ) -> Result<Self::Shape, String> {
        A::boolean(object, tool, operation)
    }
    /// Clips the analytic body with the supplied oriented plane.
    fn cut_half_space(
        shape: &Self::Shape,
        origin: [f64; 3],
        normal: [f64; 3],
    ) -> Result<Self::Shape, String> {
        A::cut_half_space(shape, origin, normal)
    }
    fn edge_midpoints(shape: &Self::Shape) -> Result<Vec<[f64; 3]>, String> {
        A::edge_midpoints(shape)
    }
    /// Counts requested edges before invoking the real fillet and completed edges only on success.
    fn fillet(
        shape: &Self::Shape,
        edge_midpoints: &[[f64; 3]],
        radius: f64,
        tolerance: f64,
    ) -> Result<Self::Shape, String> {
        let mut counts = BLENDS.get();
        counts.requested += edge_midpoints.len();
        BLENDS.set(counts);
        let result = A::fillet(shape, edge_midpoints, radius, tolerance)?;
        counts.made += edge_midpoints.len();
        BLENDS.set(counts);
        Ok(result)
    }
    /// Returns the analytic body's bounds in millimetres.
    fn bounds(shape: &Self::Shape) -> Result<Bounds, String> {
        A::bounds(shape)
    }
    /// Returns the analytic body's volume in cubic millimetres.
    fn volume(shape: &Self::Shape) -> Result<f64, String> {
        A::volume(shape)
    }
    /// Returns the analytic body's signed shell volumes in cubic millimetres.
    fn shell_volumes(shape: &Self::Shape) -> Result<Vec<f64>, String> {
        A::shell_volumes(shape)
    }
    fn is_valid(shape: &Self::Shape) -> Result<bool, String> {
        A::is_valid(shape)
    }
}

/// Returns a completed analytic body and its measured fillet counts; failed features remain errors.
pub fn build(params: &Params) -> Result<(gridfinity_brep::Shape, Blends), String> {
    BLENDS.set(Blends::default());
    let shape = gridfinity_model_backends::try_build::<Observed>(params)?;
    Ok((shape, BLENDS.get()))
}

/// Successful, absent and refused fillets produce distinct measured outcomes.
#[test]
fn fillet_counts_follow_actual_kernel_results() {
    let (_, rounded) = build(&Params::rect(1, 1)).expect("rounded bin builds");
    assert!(rounded.requested > 0, "the fixture asks for a floor fillet");
    assert_eq!(rounded.made, rounded.requested);
    let (sharp, absent) = build(&Params {
        floor_fillet: 0.0,
        ..Params::rect(1, 1)
    })
    .expect("sharp bin builds");
    assert_eq!((absent.requested, absent.made), (0, 0));
    let refused = Observed::fillet(&sharp, &[[1e6, 1e6, 1e6]], 1.0, 1e-7);
    assert!(refused.is_err(), "an absent edge cannot be filleted");
    let counts = BLENDS.get();
    assert_eq!((counts.requested, counts.made), (1, 0));
}
