//! Four-sided tessellation boundaries retain every shared edge sample while joining collinear boundary runs.

use super::EdgeSamples;
use crate::geom::Curve;
use crate::math::Vec3;
use crate::topo::{EdgeId, Solid};

/// Reports whether two directed straight edges continue along the same line at their shared vertex.
fn continues(solid: &Solid, a: (EdgeId, bool), b: (EdgeId, bool)) -> bool {
    let (ea, eb) = (&solid.edges[a.0], &solid.edges[b.0]);
    let (Curve::Line { dir: da, .. }, Curve::Line { dir: db, .. }) = (&ea.curve, &eb.curve) else {
        return false;
    };
    let end = if a.1 { ea.v1 } else { ea.v0 };
    let start = if b.1 { eb.v0 } else { eb.v1 };
    assert_eq!(end, start, "consecutive tessellation edges share a vertex");
    let da = **da * (ea.t1 - ea.t0).signum() * if a.1 { 1.0 } else { -1.0 };
    let db = **db * (eb.t1 - eb.t0).signum() * if b.1 { 1.0 } else { -1.0 };
    da.dot(db) > 0.0 && da.cross(db).length() < 1e-10
}

/// Returns four boundary runs with original edge samples in loop order, or declines a non-quadrilateral face.
pub(super) fn sides(solid: &Solid, fid: usize, es: &EdgeSamples) -> Option<[Vec<Vec3>; 4]> {
    let edges = solid.outer_edges(fid);
    if solid.n_inners(fid) != 0 || edges.len() < 4 {
        return None;
    }
    let n = edges.len();
    let start = (0..n).find(|&i| !continues(solid, edges[(i + n - 1) % n], edges[i]))?;
    let mut runs: Vec<Vec<Vec3>> = Vec::new();
    for offset in 0..n {
        let i = (start + offset) % n;
        let (e, forward) = edges[i];
        let samples = es.get(e);
        assert!(
            samples.len() >= 2,
            "a tessellation edge includes both endpoints"
        );
        if offset == 0 || !continues(solid, edges[(i + n - 1) % n], edges[i]) {
            runs.push(Vec::new());
        }
        let run = runs
            .last_mut()
            .expect("each boundary sample belongs to a run");
        if !run.is_empty() {
            run.pop();
        }
        if forward {
            run.extend_from_slice(samples);
        } else {
            run.extend(samples.iter().rev().copied());
        }
    }
    runs.try_into().ok()
}
