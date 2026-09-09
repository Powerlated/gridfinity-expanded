//! The bin's outer profile, walked off its cells.
//!
//! `boundary_steps` turns a polyomino into one `Step` list per boundary loop,
//! travelling with material on the left; `author_outer_loop` turns each of
//! those into segments -- pitch lines inset `HALF_TOL`, with corners struck at
//! `OUTER_R` wherever a wall actually turns them and squared where none does.
//!
//! Everything here is about the *outside* of the bin. What the cavity does
//! inside it is `cavity`'s, and the two meet through `on_outline` and the
//! clipping in `opening`.

use super::*;
use crate::layout::{GridCell, GridEdge, Orientation};
use gridfinity_sketch::math::Vec2;
use gridfinity_sketch::region2d::point_seg_distance;
use gridfinity_sketch::round::short_arc;
use gridfinity_sketch::sketch::{COINCIDENT, Seg};
use std::collections::{HashMap, HashSet};

#[derive(Clone, Copy, Debug)]
pub(super) struct Step {
    pub(super) from: (i32, i32),
    pub(super) to: (i32, i32),
    pub(super) edge: GridEdge,
}

impl Step {
    pub(super) fn dir(&self) -> (i32, i32) {
        (self.to.0 - self.from.0, self.to.1 - self.from.1)
    }
}

pub(super) fn boundary_steps(cells: &[GridCell]) -> Vec<Vec<Step>> {
    let set: HashSet<GridCell> = cells.iter().copied().collect();
    let present = |x: i32, y: i32| set.contains(&GridCell { x, y });
    let mut adj: HashMap<(i32, i32), Vec<Step>> = HashMap::new();
    for &c in cells {
        let (x, y) = (c.x, c.y);
        if !present(x, y - 1) {
            let s = Step {
                from: (x, y),
                to: (x + 1, y),
                edge: GridEdge {
                    x,
                    y,
                    orientation: Orientation::H,
                },
            };
            adj.entry(s.from).or_default().push(s);
        }
        if !present(x + 1, y) {
            let s = Step {
                from: (x + 1, y),
                to: (x + 1, y + 1),
                edge: GridEdge {
                    x: x + 1,
                    y,
                    orientation: Orientation::V,
                },
            };
            adj.entry(s.from).or_default().push(s);
        }
        if !present(x, y + 1) {
            let s = Step {
                from: (x + 1, y + 1),
                to: (x, y + 1),
                edge: GridEdge {
                    x,
                    y: y + 1,
                    orientation: Orientation::H,
                },
            };
            adj.entry(s.from).or_default().push(s);
        }
        if !present(x - 1, y) {
            let s = Step {
                from: (x, y + 1),
                to: (x, y),
                edge: GridEdge {
                    x,
                    y,
                    orientation: Orientation::V,
                },
            };
            adj.entry(s.from).or_default().push(s);
        }
    }

    let mut used: HashSet<((i32, i32), (i32, i32))> = HashSet::new();
    let mut starts: Vec<(i32, i32)> = adj.keys().copied().collect();
    starts.sort_unstable();
    let mut loops = Vec::new();
    for &start in &starts {
        loop {
            let Some(&first) = adj[&start].iter().find(|s| !used.contains(&(s.from, s.to))) else {
                break;
            };
            used.insert((first.from, first.to));
            let mut steps = vec![first];
            let mut cur = first;
            while cur.to != start {
                let din = cur.dir();
                let prefs = [(-din.1, din.0), din, (din.1, -din.0)];
                let mut next: Option<Step> = None;
                'outer: for d in prefs {
                    if let Some(cands) = adj.get(&cur.to) {
                        for &s in cands {
                            if s.dir() == d && !used.contains(&(s.from, s.to)) {
                                next = Some(s);
                                break 'outer;
                            }
                        }
                    }
                }
                let Some(nxt) = next else { break };
                used.insert((nxt.from, nxt.to));
                steps.push(nxt);
                cur = nxt;
            }
            loops.push(steps);
        }
    }
    loops
}

pub(super) fn mm(p: (i32, i32), pitch: f64) -> Vec2 {
    Vec2::new(p.0 as f64 * pitch, p.1 as f64 * pitch)
}

pub(super) fn left_of(d: (i32, i32)) -> Vec2 {
    Vec2::new(-d.1 as f64, d.0 as f64)
}

pub(super) fn dirv(d: (i32, i32)) -> Vec2 {
    Vec2::new(d.0 as f64, d.1 as f64)
}

/// Author one boundary loop's segments: pitch lines inset `HALF_TOL`, with
/// corners struck at `OUTER_R` where the wall turns them.
///
/// A corner is rounded only when a wall actually turns it -- a convex corner
/// with the same walled-ness either side, or a reentrant one with a wall on
/// both edges. Everything else is squared, because a rounded corner's bulge
/// stands `OUTER_R - HALF_TOL` past both pitch lines and is legitimate only as
/// the outside of a wall.
pub(super) fn author_outer_loop(
    steps: &[Step],
    pitch: f64,
    walled: &dyn Fn(&GridEdge) -> bool,
) -> Vec<Seg> {
    let n = steps.len();
    let mut segs: Vec<Seg> = Vec::new();
    for k in 0..n {
        let s = &steps[k];
        let s_next = &steps[(k + 1) % n];
        let d = dirv(s.dir());
        let nrm = left_of(s.dir());
        let from = mm(s.from, pitch);
        let to = mm(s.to, pitch);

        let a = from + d * PEG_TANGENT + nrm * HALF_TOL;
        let b = to - d * PEG_TANGENT + nrm * HALF_TOL;
        segs.push(Seg::Line { a, b });

        let d1 = dirv(s_next.dir());
        let n1 = left_of(s_next.dir());
        let cross = d.x * d1.y - d.y * d1.x;
        let start = to - d * PEG_TANGENT + nrm * HALF_TOL;
        let end = to + d1 * PEG_TANGENT + n1 * HALF_TOL;
        let same_side = walled(&s.edge) == walled(&s_next.edge);
        // Rounding a reentrant corner is a property of the *wall* that turns it,
        // so it takes a wall on both edges. The arc is struck about a centre
        // `OUTER_R` inside each inset line, which puts it `OUTER_R - HALF_TOL`
        // past both **pitch** lines, out over a cell the bin does not occupy --
        // the overhang `carve_to_cells` reaches for with
        // `REENTRANT_FILLET_OVERHANG`. That bulge is legitimate only as the
        // outside of a wall.
        //
        // Open one of the two edges and `same_side` already squares the corner.
        // Open *both* and `same_side` held, so the corner was still rounded --
        // while the cavity, which subtracts no strip for an open edge, ran out
        // only as far as the pitch lines. `cavity & outline` then clipped away
        // every other scrap of wall and left the bulge standing alone: a
        // 2.154 mm curved triangle rising 19.8 mm from the floor, unattached
        // above it, in the middle of the doorway the two openings made.
        let corner_walled = walled(&s.edge) && walled(&s_next.edge);
        if cross.abs() < TURN_SIGN {
            segs.push(Seg::Line { a: start, b: end });
        } else if cross > 0.0 && same_side {
            let c = mm(s.to, pitch);
            let center = c + nrm * (HALF_TOL + OUTER_R) + n1 * (HALF_TOL + OUTER_R);
            let a0 = f64::atan2(start.y - center.y, start.x - center.x);
            let a1 = f64::atan2(end.y - center.y, end.x - center.x);
            let (a0, a1) = short_arc(a0, a1);
            segs.push(Seg::Arc {
                a: start,
                b: end,
                center,
                radius: OUTER_R,
                a0,
                a1,
            });
        } else if cross < 0.0 && same_side && corner_walled {
            let q = mm(s.to, pitch) + nrm * HALF_TOL + n1 * HALF_TOL;
            let center = q - nrm * OUTER_R - n1 * OUTER_R;
            let t1 = center + nrm * OUTER_R;
            let t2 = center + n1 * OUTER_R;
            // The tangent points stand `OUTER_R - HALF_TOL` beyond the pitch
            // corner along each axis, and the arc between them stays nearer than
            // that, so this is the whole of the bulge. `carve_to_cells` claims
            // exactly `REENTRANT_FILLET_OVERHANG` of the empty cell to keep it;
            // `spec` holds the two constants to that relation, so no run-time
            // check is needed here.
            let a0 = f64::atan2(t1.y - center.y, t1.x - center.x);
            let a1 = f64::atan2(t2.y - center.y, t2.x - center.x);
            let (a0, a1) = short_arc(a0, a1);
            segs.push(Seg::Line { a: start, b: t1 });
            segs.push(Seg::Arc {
                a: t1,
                b: t2,
                center,
                radius: OUTER_R,
                a0,
                a1,
            });
            segs.push(Seg::Line { a: t2, b: end });
        } else {
            let q = mm(s.to, pitch) + nrm * HALF_TOL + n1 * HALF_TOL;
            segs.push(Seg::Line { a: start, b: q });
            segs.push(Seg::Line { a: q, b: end });
        }
    }
    segs
}

pub(super) fn on_outline(outline: &[Vec<Seg>], p: Vec2) -> bool {
    outline
        .iter()
        .flatten()
        .any(|sg| point_seg_distance(p, sg) < COINCIDENT)
}
