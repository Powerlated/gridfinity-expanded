//! Kernel-neutral feature construction of Gridfinity bins.
//!
//! `outline`, `cavity`, `opening` and `wall` plan in two dimensions; this
//! module is where their loops become a body, in the five operations of
//! `crate::kernel`: the outline is **extruded** to a prism, each cell's peg is
//! **lofted** through three rings, cavities and fastener bores are **cut**, a
//! sloped floor is a cut against a half space, the pegs are **fused** on, and
//! the cavity floor is **filleted** along edges this module names from its own
//! planning rather than by asking the backend what edges exist.
//!
//! ## Floor fillets and inner walls
//!
//! A floor blend is emitted only for a cavity that contains **no** inner wall.
//! A blend running into an arbitrary wall junction has no clean run-out --
//! neither backend produces a valid body for one -- so where a compartment
//! holds a wall the wall wins and the floor there is left square. A requested
//! `floor_fillet` is therefore honoured in wall-free compartments and silently
//! not honoured inside a compartment an inner wall crosses. Wall-free bins are
//! unaffected.

use super::*;
use crate::error::{ModelError, Stage, Staged};
use crate::kernel::{Boolean, FeatureKernel, FilletEdge, Profile};
use crate::layout::{GridCell, effective_walls};
use gridfinity_sketch::region2d::point_seg_distance;
use gridfinity_sketch::region2d::{region_difference, region_union};
use gridfinity_sketch::round::seg_mid;
use gridfinity_sketch::sketch::{COINCIDENT, Seg, Sketch, loop_area, point_in_segs, reverse_loop};

fn slope_span(cells: &[GridCell], pitch: f64, ux: f64, uy: f64) -> (f64, f64) {
    let mut min_a = f64::INFINITY;
    let mut max_a = f64::NEG_INFINITY;
    for c in cells {
        for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
            let a = ux * (c.x + dx) as f64 * pitch + uy * (c.y + dy) as f64 * pitch;
            min_a = min_a.min(a);
            max_a = max_a.max(a);
        }
    }
    (min_a, (max_a - min_a).max(1e-6))
}

fn uphill_unit(dir: SlopeDir) -> (f64, f64) {
    match dir {
        SlopeDir::PlusX => (-1.0, 0.0),
        SlopeDir::MinusX => (1.0, 0.0),
        SlopeDir::PlusY => (0.0, -1.0),
        SlopeDir::MinusY => (0.0, 1.0),
    }
}

/// A closed, flat bin over `cells`, built as an outer prism and peg lofts
/// minus its planned cavity prisms and optional fastener bores.
pub(super) fn build_closed_flat_bin<K: FeatureKernel>(
    p: &Params,
    cells: &[GridCell],
    pockets: &[Pocket],
    slope: Option<BinSlope>,
) -> Result<K::Shape, ModelError> {
    if cells.is_empty() {
        return Err(ModelError::refused(
            Stage::EmptyModel,
            "a bin with no cells has no body",
        ));
    }
    let walls = effective_walls(cells, cells, &p.open_edges, &p.divider_edges);
    let openish = !walls.open.is_empty();
    let walled = |edge: &crate::layout::GridEdge| walls.walled.contains(edge);
    let outline: Vec<Vec<Seg>> = boundary_steps(cells)
        .iter()
        .map(|steps| author_outer_loop(steps, p.pitch, &walled))
        .collect();
    let mut body = prisms_of_region::<K>(&outline, PEG_HEIGHT, p.total_height() - PEG_HEIGHT)?;

    let (w_bot, w_mid, w_top) = peg_widths(p.pitch);
    let mut pegs = Vec::with_capacity(cells.len());
    for &cell in cells {
        let bottom = vec![peg_profile(cell, p.pitch, w_bot, PEG_R_BOTTOM)];
        let middle = vec![peg_profile(cell, p.pitch, w_mid, PEG_R_MID)];
        let top = vec![peg_profile(cell, p.pitch, w_top, OUTER_R)];
        let mut peg = K::loft(&[
            (bottom, 0.0),
            (middle.clone(), PEG_Z1),
            (middle, PEG_Z2),
            (top, PEG_HEIGHT),
        ])
        .staged(Stage::Loft, "a bin peg")?;
        for tool in fastener_tools::<K>(p, cell)? {
            peg = K::boolean(&peg, &tool, Boolean::Cut)
                .staged(Stage::Boolean, "a peg fastener recess")?;
        }
        pegs.push(peg);
    }

    let wt = buildable_wall_thickness(p.wall_thickness, openish, slope.is_some());
    let rc = p.cavity_corner_radius.max((OUTER_R - wt).max(0.0));
    let fr = buildable_floor_fillet(
        p.floor_fillet,
        p.total_height() - (BASE_TOTAL_HEIGHT + FLOOR_THICKNESS),
        rc,
        slope.is_some(),
    );
    let ramp = slope.map(|sl| {
        let (ux, uy) = uphill_unit(sl.dir);
        let (min_a, span) = slope_span(cells, p.pitch, ux, uy);
        let depth = p.total_height() - (BASE_TOTAL_HEIGHT + FLOOR_THICKNESS);
        let rise = (sl
            .angle_deg
            .to_radians()
            .tan()
            .clamp(0.0, MAX_SLOPE_GRADIENT)
            * span)
            .min(depth - SLOPE_RIM_HEADROOM)
            .max(0.0);
        let gradient = if span > MIN_SLOPE_SPAN {
            rise / span
        } else {
            0.0
        };
        let origin = gridfinity_sketch::math::Vec3::new(
            0.0,
            0.0,
            BASE_TOTAL_HEIGHT + FLOOR_THICKNESS - gradient * min_a,
        );
        let normal =
            gridfinity_sketch::math::Vec3::new(-gradient * ux, -gradient * uy, 1.0).normalize();
        (origin, normal)
    });
    let cavities = if pockets.is_empty() {
        walked_cavity(cells, p.pitch, &walls, wt)
    } else {
        pocket_cavity(pockets)
    };
    let mut floor_edges = Vec::new();
    let spans = open_spans(cells, p.pitch, &walls);
    for (outer, holes) in cavities {
        let outer = if openish {
            shape_cavity_loop_open(&outer, rc, fr, &spans)
        } else {
            shape_cavity_loop(&outer, rc, fr)
        };
        let holes: Vec<Vec<Seg>> = holes
            .iter()
            .map(|hole| shape_cavity_loop(hole, rc, fr))
            .collect();
        let clipped = if openish {
            clip_cavity_to_outline(&outer, &outline)
        } else {
            vec![outer]
        };
        for clipped_outer in clipped {
            let owned_holes: Vec<Vec<Seg>> = holes
                .iter()
                .filter(|hole| point_in_segs(hole[0].start(), &clipped_outer))
                .cloned()
                .collect();
            let cavity: Profile = std::iter::once(clipped_outer.clone())
                .chain(owned_holes.iter().cloned())
                .collect();
            let cavity_depth = p.total_height() - (BASE_TOTAL_HEIGHT + FLOOR_THICKNESS);
            let mut wall_regions = Vec::new();
            for wall in &p.inner_walls {
                let height = wall.height.unwrap_or(cavity_depth).min(cavity_depth);
                let loops = inner_wall_loops_in(wall, fr, &clipped_outer);
                if height <= 0.0 || loops.is_empty() {
                    continue;
                }
                wall_regions.push((height, loops));
            }

            // A wall is material omitted from one full-height cavity cut. A
            // partial wall is then opened only above its top. This avoids the
            // coplanar slice seams produced by stacking cavity prisms.
            let all_walls = wall_regions
                .iter()
                .map(|(_, loops)| loops.clone())
                .reduce(|a, b| region_union(&a, &b));
            let cut_region = all_walls
                .as_ref()
                .map_or_else(|| cavity.clone(), |walls| region_difference(&cavity, walls));
            if cut_region.is_empty() {
                continue;
            }
            let mut tool = prisms_of_region::<K>(
                &cut_region,
                BASE_TOTAL_HEIGHT + FLOOR_THICKNESS,
                cavity_depth,
            )?;
            if let Some((origin, normal)) = ramp {
                tool = K::cut_half_space(
                    &tool,
                    [origin.x, origin.y, origin.z],
                    [-normal.x, -normal.y, -normal.z],
                )
                .staged(Stage::Boolean, "a cavity trimmed to its sloped floor")?;
            }
            body = K::boolean(&body, &tool, Boolean::Cut)
                .staged(Stage::Boolean, "a hollowed bin cavity")?;

            let mut partial_heights: Vec<f64> = wall_regions
                .iter()
                .map(|(height, _)| *height)
                .filter(|height| *height < cavity_depth - 1e-9)
                .collect();
            partial_heights.sort_by(f64::total_cmp);
            partial_heights.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
            for height in partial_heights {
                let at_height = wall_regions
                    .iter()
                    .filter(|(h, _)| (*h - height).abs() < 1e-9)
                    .map(|(_, loops)| loops.clone())
                    .reduce(|a, b| region_union(&a, &b))
                    .unwrap_or_default();
                let taller = wall_regions
                    .iter()
                    .filter(|(h, _)| *h > height + 1e-9)
                    .map(|(_, loops)| loops.clone())
                    .reduce(|a, b| region_union(&a, &b));
                let top_region = taller.map_or(at_height.clone(), |keep| {
                    region_difference(&at_height, &keep)
                });
                if top_region.is_empty() {
                    continue;
                }
                let top_tool = prisms_of_region::<K>(
                    &top_region,
                    BASE_TOTAL_HEIGHT + FLOOR_THICKNESS + height,
                    cavity_depth - height,
                )?;
                body = K::boolean(&body, &top_tool, Boolean::Cut)
                    .staged(Stage::Boolean, "a partial-height wall")?;
            }

            // A floor blend cannot terminate cleanly against an arbitrary wall
            // junction in either backend. Preserve it in wall-free cavities;
            // the wall itself takes precedence where the two features conflict.
            if fr > MIN_USEFUL_BLEND && wall_regions.is_empty() {
                let floor_z = BASE_TOTAL_HEIGHT + FLOOR_THICKNESS;
                let wall_segments: Vec<&Seg> = all_walls.iter().flatten().flatten().collect();
                floor_edges.extend(cut_region.iter().flatten().filter_map(|segment| {
                    let mid = seg_mid(segment);
                    let belongs_to_cavity = cavity
                        .iter()
                        .flatten()
                        .any(|original| point_seg_distance(mid, original) < COINCIDENT);
                    let near_wall = wall_segments.iter().any(|wall| {
                        [segment.start(), mid, segment.end()]
                            .into_iter()
                            .any(|point| point_seg_distance(point, wall) <= fr + COINCIDENT)
                    });
                    if !belongs_to_cavity || near_wall || (openish && on_outline(&outline, mid)) {
                        None
                    } else {
                        Some(FilletEdge {
                            midpoint: [mid.x, mid.y, floor_z],
                            radius: fr,
                        })
                    }
                }));
            }
        }
    }

    if fr > MIN_USEFUL_BLEND {
        if !floor_edges.is_empty() {
            body =
                K::fillet(&body, &floor_edges, 1e-7).staged(Stage::Fillet, "the cavity floor")?;
        }
    }
    for peg in pegs {
        body = K::boolean(&body, &peg, Boolean::Fuse)
            .staged(Stage::Boolean, "a bin peg joined to the body")?;
    }
    if !K::is_valid(&body).staged(Stage::Validation, "the finished bin")? {
        return Err(ModelError::new(
            Stage::Validation,
            "the finished bin",
            format!("{} built an invalid body", K::NAME),
        ));
    }
    Ok(body)
}

pub(super) fn prisms_of_region<K: FeatureKernel>(
    loops: &[Vec<Seg>],
    z: f64,
    height: f64,
) -> Result<K::Shape, ModelError> {
    let mut outers: Vec<(Vec<Seg>, Vec<Vec<Seg>>)> = loops
        .iter()
        .filter(|one| loop_area(one) > 0.0)
        .map(|one| (one.clone(), Vec::new()))
        .collect();
    for hole in loops.iter().filter(|one| loop_area(one) < 0.0) {
        let point = hole[0].start();
        let owner = outers
            .iter()
            .enumerate()
            .filter(|(_, (outer, _))| gridfinity_sketch::sketch::point_in_segs(point, outer))
            .min_by(|(_, (a, _)), (_, (b, _))| {
                loop_area(a)
                    .partial_cmp(&loop_area(b))
                    .expect("finite outline areas compare")
            })
            .map(|(i, _)| i)
            .ok_or_else(|| {
                ModelError::refused(
                    Stage::Profile,
                    "an outline hole lies inside no material island",
                )
            })?;
        outers[owner].1.push(reverse_loop(hole));
    }
    let mut result: Option<K::Shape> = None;
    for (outer, holes) in outers {
        let profile: Profile = std::iter::once(outer).chain(holes).collect();
        let island = K::prism(&profile, z, height).staged(Stage::Extrude, "a bin outline")?;
        result = Some(match result {
            Some(body) => K::boolean(&body, &island, Boolean::Fuse)
                .staged(Stage::Boolean, "two bin islands")?,
            None => island,
        });
    }
    result.ok_or_else(|| {
        ModelError::refused(Stage::Profile, "a bin outline contains no material island")
    })
}

fn fastener_tools<K: FeatureKernel>(
    p: &Params,
    cell: GridCell,
) -> Result<Vec<K::Shape>, ModelError> {
    let sections: Vec<(f64, f64)> = match (p.magnet_holes, p.screw_holes) {
        (true, true) => vec![(MAGNET_RADIUS, MAGNET_DEPTH), (SCREW_RADIUS, SCREW_DEPTH)],
        (true, false) => vec![(MAGNET_RADIUS, MAGNET_DEPTH)],
        (false, true) => vec![(SCREW_RADIUS, SCREW_DEPTH)],
        (false, false) => return Ok(Vec::new()),
    };
    let centre = gridfinity_sketch::math::Vec2::new(
        (cell.x as f64 + 0.5) * p.pitch,
        (cell.y as f64 + 0.5) * p.pitch,
    );
    let inset = fastener_inset(p.pitch);
    let mut tools = Vec::new();
    for (dx, dy) in FASTENER_QUADRANTS {
        for &(radius, depth) in &sections {
            let loop_ = Sketch::circle(centre.x + dx * inset, centre.y + dy * inset, radius)
                .loops
                .remove(0);
            tools.push(
                K::prism(&vec![loop_], 0.0, depth).staged(Stage::Extrude, "a fastener recess")?,
            );
        }
    }
    Ok(tools)
}
