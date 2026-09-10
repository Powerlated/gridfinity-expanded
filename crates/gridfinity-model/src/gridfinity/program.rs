//! Kernel-neutral feature construction of Gridfinity bins.
//!
//! `outline`, `cavity`, `opening` and `wall` plan in two dimensions; this
//! module is where their loops become a body, in the five operations of
//! `crate::program`: the outline is **extruded** to a prism, each cell's peg is
//! **lofted** through three rings, cavities and fastener bores are **cut**, a
//! sloped floor is a cut against a half space, the pegs are **fused** on, and
//! the cavity floor is **filleted** through a semantic selector that each
//! backend resolves against its own topology.

use super::*;
use crate::error::{ModelError, Stage};
use crate::layout::{GridCell, effective_walls};
use crate::program::{Boolean, EdgeSelector, Plane, Profile, ProgramBuilder, ShapeId};
use gridfinity_sketch::round::seg_mid;
use gridfinity_sketch::sketch::{Seg, Sketch, loop_area, point_in_segs, reverse_loop};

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
    (min_a, max_a - min_a)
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
pub(super) fn plan_bin_body(
    program: &mut ProgramBuilder,
    p: &Params,
    cells: &[GridCell],
    pockets: &[Pocket],
    slope: Option<BinSlope>,
) -> Result<ShapeId, ModelError> {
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
    let mut body = prisms_of_region(program, &outline, PEG_HEIGHT, p.total_height() - PEG_HEIGHT)?;

    let (w_bot, w_mid, w_top) = peg_widths(p.pitch);
    let mut pegs = Vec::with_capacity(cells.len());
    for &cell in cells {
        let bottom = vec![peg_profile(cell, p.pitch, w_bot, PEG_R_BOTTOM)];
        let middle = vec![peg_profile(cell, p.pitch, w_mid, PEG_R_MID)];
        let top = vec![peg_profile(cell, p.pitch, w_top, OUTER_R)];
        let mut peg = program.loft(
            vec![
                (bottom, 0.0),
                (middle.clone(), PEG_Z1),
                (middle, PEG_Z2),
                (top, PEG_HEIGHT),
            ],
            "a bin peg",
        );
        for tool in fastener_tools(program, p, cell) {
            peg = program.boolean(peg, tool, Boolean::Cut, "a peg fastener recess");
        }
        pegs.push(peg);
    }

    let wt = p.wall_thickness;
    let rc = p.cavity_corner_radius;
    let fr = p.floor_fillet;
    let floor_z = BASE_TOTAL_HEIGHT + FLOOR_THICKNESS;
    let cavity_depth = p.total_height() - floor_z;
    let ramp = slope
        .map(|sl| {
        let (ux, uy) = uphill_unit(sl.dir);
        let (min_a, span) = slope_span(cells, p.pitch, ux, uy);
        let gradient = sl.angle_deg.to_radians().tan();
        let rise = gradient * span;
        if !rise.is_finite() || rise >= cavity_depth {
            return Err(ModelError::new(
                Stage::InvalidParams,
                "a bin slope",
                format!(
                    "the requested {} degree slope rises {rise} mm across the bin, but its cavity is only {cavity_depth} mm deep",
                    sl.angle_deg
                ),
            ));
        }
        let origin = gridfinity_sketch::math::Vec3::new(
            0.0,
            0.0,
            floor_z - gradient * min_a,
        );
        let normal =
            gridfinity_sketch::math::Vec3::new(-gradient * ux, -gradient * uy, 1.0).normalize();
        Ok((origin, normal))
    })
        .transpose()?;
    let floor_plane = ramp.map_or(
        Plane {
            origin: [0.0, 0.0, floor_z],
            normal: [0.0, 0.0, 1.0],
        },
        |(origin, normal)| Plane {
            origin: [origin.x, origin.y, origin.z],
            normal: [normal.x, normal.y, normal.z],
        },
    );
    let cavities = if pockets.is_empty() {
        walked_cavity(cells, p.pitch, &walls, wt)
    } else {
        pocket_cavity(pockets)
    };
    let mut floor_boundary = Vec::new();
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
            let mut tool = program.prism(cavity.clone(), floor_z, cavity_depth, "a bin cavity");
            if let Some((origin, normal)) = ramp {
                tool = program.cut_half_space(
                    tool,
                    [origin.x, origin.y, origin.z],
                    [-normal.x, -normal.y, -normal.z],
                    "a cavity trimmed to its sloped floor",
                );
            }
            body = program.boolean(body, tool, Boolean::Cut, "a hollowed bin cavity");

            floor_boundary.extend(
                cavity
                    .iter()
                    .flatten()
                    .filter(|segment| !openish || !on_outline(&outline, seg_mid(segment)))
                    .copied(),
            );
            for wall in &p.inner_walls {
                let height = wall.height.unwrap_or(cavity_depth);
                if height > cavity_depth {
                    return Err(ModelError::new(
                        Stage::InvalidParams,
                        "an inner wall",
                        format!(
                            "its requested {height} mm height exceeds the {cavity_depth} mm cavity depth"
                        ),
                    ));
                }
                let loops = inner_wall_loops_in(wall, fr, &clipped_outer);
                if loops.is_empty() {
                    continue;
                }
                floor_boundary.extend(loops.iter().flatten().cloned());
                let wall = prisms_of_region(program, &loops, floor_z, height)?;
                body = program.boolean(body, wall, Boolean::Fuse, "an inner wall");
            }
        }
    }

    for peg in pegs {
        body = program.boolean(body, peg, Boolean::Fuse, "a bin peg joined to the body");
    }
    if fr > 0.0 {
        body = program.fillet(
            body,
            EdgeSelector::CavityFloor {
                boundary: floor_boundary,
                plane: floor_plane,
            },
            fr,
            1e-7,
            "the cavity floor",
        );
    }
    program.require_valid(body, "the finished bin");
    Ok(body)
}

pub(super) fn prisms_of_region(
    program: &mut ProgramBuilder,
    loops: &[Vec<Seg>],
    z: f64,
    height: f64,
) -> Result<ShapeId, ModelError> {
    let profiles = profiles_of_region(loops)?;
    let mut result: Option<ShapeId> = None;
    for profile in profiles {
        let island = program.prism(profile, z, height, "a bin outline");
        result = Some(match result {
            Some(body) => program.boolean(body, island, Boolean::Fuse, "two bin islands"),
            None => island,
        });
    }
    result.ok_or_else(|| {
        ModelError::refused(Stage::Profile, "a bin outline contains no material island")
    })
}

/// Turns arbitrarily nested region loops into one conventional profile per
/// material island, shared by ordinary and through-body prisms.
pub(super) fn profiles_of_region(loops: &[Vec<Seg>]) -> Result<Vec<Profile>, ModelError> {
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
    if outers.is_empty() {
        return Err(ModelError::refused(
            Stage::Profile,
            "a bin outline contains no material island",
        ));
    }
    Ok(outers
        .into_iter()
        .map(|(outer, holes)| std::iter::once(outer).chain(holes).collect())
        .collect())
}

fn fastener_tools(program: &mut ProgramBuilder, p: &Params, cell: GridCell) -> Vec<ShapeId> {
    let sections: Vec<(f64, f64)> = match (p.magnet_holes, p.screw_holes) {
        (true, true) => vec![(MAGNET_RADIUS, MAGNET_DEPTH), (SCREW_RADIUS, SCREW_DEPTH)],
        (true, false) => vec![(MAGNET_RADIUS, MAGNET_DEPTH)],
        (false, true) => vec![(SCREW_RADIUS, SCREW_DEPTH)],
        (false, false) => return Vec::new(),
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
            tools.push(program.prism(vec![loop_], 0.0, depth, "a fastener recess"));
        }
    }
    tools
}
