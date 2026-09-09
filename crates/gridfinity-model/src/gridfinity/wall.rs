//! Free-form inner-wall profiles clipped to the cavity that contains them.
//!
//! A wall the user drew anywhere in the bin is not a boundary edge and cannot be
//! walked; it is a rectangle of material standing in the cavity, so
//! `inner_wall_quad` gives it its rounded outline. `inner_wall_loops_in` clips
//! that outline to one cavity, so a wall may meet the perimeter without adding
//! material outside the bin.

use super::*;
use gridfinity_sketch::math::Vec2;
use gridfinity_sketch::region2d::region_intersection;
use gridfinity_sketch::round::short_arc;
use gridfinity_sketch::sketch::{Seg, loop_area, reverse_loop};

pub(super) fn inner_wall_quad(w: &InnerWall, r: f64) -> Option<Vec<Seg>> {
    let a = Vec2::new(w.x1, w.y1);
    let b = Vec2::new(w.x2, w.y2);
    let d = b - a;
    let len = d.length();
    if len < 0.1 {
        return None;
    }
    let u = d / len;
    let n = Vec2::new(-u.y, u.x);
    let hw = w.width.max(0.4) / 2.0;
    let (p0, p1, p2, p3) = (a - n * hw, b - n * hw, b + n * hw, a + n * hw);
    let sharp = vec![
        Seg::Line { a: p0, b: p1 },
        Seg::Line { a: p1, b: p2 },
        Seg::Line { a: p2, b: p3 },
        Seg::Line { a: p3, b: p0 },
    ];
    let mut corners = vec![p0, p1, p2, p3];
    let sharp = if loop_area(&sharp) < 0.0 {
        corners.reverse();
        reverse_loop(&sharp)
    } else {
        sharp
    };
    let r = r.min(hw).min(len / 2.0);
    if r < MIN_QUAD_ROUND {
        return Some(sharp);
    }
    let n_c = corners.len();
    let tangents: Vec<(Vec2, Vec2, Vec2)> = (0..n_c)
        .map(|i| {
            let v = corners[i];
            let din = (v - corners[(i + n_c - 1) % n_c]).normalize();
            let dout = (corners[(i + 1) % n_c] - v).normalize();
            let t_in = v - din * r;
            (t_in, v + dout * r, t_in + Vec2::new(-din.y, din.x) * r)
        })
        .collect();
    let mut out = Vec::with_capacity(n_c * 2);
    for i in 0..n_c {
        let (t_in, t_out, center) = tangents[i];
        let a0 = f64::atan2(t_in.y - center.y, t_in.x - center.x);
        let a1 = f64::atan2(t_out.y - center.y, t_out.x - center.x);
        let (a0, a1) = short_arc(a0, a1);
        out.push(Seg::Arc {
            a: t_in,
            b: t_out,
            center,
            radius: r,
            a0,
            a1,
        });
        let next_in = tangents[(i + 1) % n_c].0;
        if (next_in - t_out).length() > MIN_STRAIGHT_RUN {
            out.push(Seg::Line {
                a: t_out,
                b: next_in,
            });
        }
    }
    Some(out)
}

pub(super) fn inner_wall_loops_in(w: &InnerWall, r: f64, outer: &[Seg]) -> Vec<Vec<Seg>> {
    let Some(quad) = inner_wall_quad(w, r) else {
        return Vec::new();
    };
    region_intersection(&[quad], &[outer.to_vec()])
        .into_iter()
        .filter(|loop_| loop_area(loop_) > 0.0)
        .collect()
}
