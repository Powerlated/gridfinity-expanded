//! Times each backend's whole build of one parameter set.
//!
//! Usage: `cargo run -p gridfinity-model-backends --example kernel_bench [reps]`.
//! The OCCT backend reports its refusal rather than failing the run when the
//! `occt` feature is off, so the analytic figure is still printed.

use gridfinity_model::Params;
use gridfinity_model::kernel::FeatureKernel;
use gridfinity_model_backends::{AnalyticFeatures, OcctFeatures};
use std::time::{Duration, Instant};

fn report<K: FeatureKernel>(params: &Params, repetitions: u32) {
    let mut total = Duration::ZERO;
    let mut volume = 0.0;
    for _ in 0..repetitions {
        let start = Instant::now();
        match gridfinity_model::gridfinity::try_build_features::<K>(params) {
            Ok(shape) => {
                total += start.elapsed();
                volume = K::volume(&shape).unwrap_or(f64::NAN);
            }
            Err(error) => {
                println!("{:<10} unavailable: {error}", K::NAME);
                return;
            }
        }
    }
    println!(
        "{:<10} {:>10.3?} total / {:>10.3?} mean over {repetitions} builds | {volume:.1} mm3",
        K::NAME,
        total,
        total / repetitions.max(1),
    );
}

fn main() -> Result<(), String> {
    let repetitions = std::env::args().nth(1).map_or(Ok(3), |value| {
        value
            .parse::<u32>()
            .map_err(|_| format!("invalid repetition count: {value}"))
    })?;
    let params = Params::default();
    report::<AnalyticFeatures>(&params, repetitions);
    report::<OcctFeatures>(&params, repetitions);
    Ok(())
}
