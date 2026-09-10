//! Kernel-neutral carving of finished bodies into printable pieces.

use super::*;
use crate::error::ModelError;
use crate::layout::{GridCell, GridFootprint, compartments, partition_cells};
use crate::program::{Program, ProgramBuilder, ShapeId};
use gridfinity_sketch::math::Vec2;
use gridfinity_sketch::rectregion::{RectF, trace_rects};

/// One printable body and its partition metadata.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BinPiece<S> {
    pub name: String,
    pub bin: usize,
    pub piece: usize,
    pub piece_count: usize,
    pub col: i32,
    pub row: i32,
    pub solid: S,
}

/// One program producing all printable pieces, paired with the metadata that
/// identifies each output node.
#[derive(Clone, Debug, PartialEq)]
pub struct PieceProgram {
    pub program: Program,
    pub pieces: Vec<BinPiece<ShapeId>>,
}

/// Intersects `whole` with the vertical prism over `piece_cells`, using
/// the same reentrant-corner reach as legacy carving, and returns one positive
/// material shell per connected island of the piece.
pub fn plan_carve_to_cells(
    pitch: f64,
    bin_cells: &[GridCell],
    piece_cells: &[GridCell],
) -> Result<Program, ModelError> {
    let mut program = ProgramBuilder::new();
    let whole = program.input();
    let piece = plan_carve_to_cells_in(&mut program, whole, pitch, bin_cells, piece_cells)?;
    Ok(program.finish(vec![piece]))
}

fn plan_carve_to_cells_in(
    program: &mut ProgramBuilder,
    whole: ShapeId,
    pitch: f64,
    bin_cells: &[GridCell],
    piece_cells: &[GridCell],
) -> Result<ShapeId, ModelError> {
    let cell_rect = |c: &GridCell| RectF::new(c.x as f64 * pitch, c.y as f64 * pitch, pitch, pitch);
    let mut rects: Vec<RectF> = piece_cells.iter().map(cell_rect).collect();
    for c in piece_cells {
        for step in [-1i32, 1] {
            let neighbour = GridCell {
                x: c.x,
                y: c.y + step,
            };
            if !bin_cells.contains(&neighbour) {
                let y = if step > 0 {
                    (c.y + 1) as f64 * pitch
                } else {
                    c.y as f64 * pitch - REENTRANT_FILLET_OVERHANG
                };
                rects.push(RectF::new(
                    c.x as f64 * pitch,
                    y,
                    pitch,
                    REENTRANT_FILLET_OVERHANG,
                ));
            }
        }
    }
    carve_with_rects(program, whole, &rects, piece_cells)
}

fn plan_carve_baseplate_to_cells(
    program: &mut ProgramBuilder,
    whole: ShapeId,
    p: &Params,
    bin_cells: &[GridCell],
    piece_cells: &[GridCell],
) -> Result<ShapeId, ModelError> {
    let grid = GridFootprint::from_cells(bin_cells)
        .expect("a baseplate piece belongs to a nonempty plate");
    let mut rects = Vec::with_capacity(piece_cells.len());
    for c in piece_cells {
        let flange = plate_cell_rect(*c, grid, p.pitch, p.plate_margin_x, p.plate_margin_y);
        let (mut x, mut y, mut w, mut h) = (flange.x, flange.y, flange.w, flange.h);
        let reach = baseplate_prism_reach(p.pitch);
        for (dx, dy) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
            if bin_cells.contains(&GridCell {
                x: c.x + dx,
                y: c.y + dy,
            }) {
                continue;
            }
            match (dx, dy) {
                (-1, 0) => {
                    x -= reach;
                    w += reach;
                }
                (1, 0) => w += reach,
                (0, -1) => {
                    y -= reach;
                    h += reach;
                }
                _ => h += reach,
            }
        }
        rects.push(RectF::new(x, y, w, h));
    }
    carve_with_rects(program, whole, &rects, piece_cells)
}

fn carve_with_rects(
    program: &mut ProgramBuilder,
    whole: ShapeId,
    rects: &[RectF],
    piece_cells: &[GridCell],
) -> Result<ShapeId, ModelError> {
    use crate::program::Boolean;
    use gridfinity_sketch::rectregion::{LoopStyle, shape_loop};
    use gridfinity_sketch::sketch::loop_area;

    let zero = |_: usize, _: Vec2, _: Vec2| 0.0;
    let loops: Vec<Vec<gridfinity_sketch::sketch::Seg>> = trace_rects(rects, &[])
        .iter()
        .map(|lp| {
            let loop_ = shape_loop(
                lp,
                &LoopStyle {
                    inset: &zero,
                    radius: &|_, _| 0.0,
                },
            );
            let area = loop_area(&loop_);
            let wrong_winding = (lp.is_hole() && area > 0.0) || (!lp.is_hole() && area < 0.0);
            if wrong_winding {
                gridfinity_sketch::sketch::reverse_loop(&loop_)
            } else {
                loop_
            }
        })
        .collect();
    let profiles = profiles_of_region(&loops)?;
    let mut tools = Vec::with_capacity(profiles.len());
    for profile in profiles {
        tools.push(program.extrude_through(profile, whole, "a piece-carving prism"));
    }
    let mut tools = tools.into_iter();
    let mut tool = tools.next().ok_or_else(|| {
        ModelError::refused(
            crate::Stage::Profile,
            "a piece-carving region has no material island",
        )
    })?;
    for island in tools {
        tool = program.boolean(tool, island, Boolean::Fuse, "two piece-carving islands");
    }
    let piece = program.boolean(
        whole,
        tool,
        Boolean::Common,
        "a printable piece carved from the body",
    );
    let islands = compartments(piece_cells, &Default::default()).len();
    program.require_positive_shells(piece, islands, "a carved piece");
    Ok(piece)
}

/// Every printable piece declared by `p`, built whole first and
/// intersected with each partition's exact cell-region prism. No legacy solid
/// is constructed or converted on this path.
pub fn plan_pieces(p: &Params) -> Result<PieceProgram, ModelError> {
    p.validate()?;
    let mut program = ProgramBuilder::new();
    if p.mode == Mode::Baseplate {
        let cells = p.all_cells();
        let mut lines = Vec::new();
        for line in p.bins.iter().flat_map(|bin| &bin.split_lines) {
            if !lines.contains(line) {
                lines.push(*line);
            }
        }
        let parts = partition_cells(&cells, &lines);
        let whole = plan_baseplate(&mut program, p)?;
        let pieces: Vec<BinPiece<ShapeId>> = parts
            .iter()
            .enumerate()
            .map(|(i, part)| {
                let name = if parts.len() == 1 {
                    "gridfinity-baseplate.stl".to_string()
                } else {
                    format!(
                        "gridfinity-baseplate-piece-{}-of-{}.stl",
                        i + 1,
                        parts.len()
                    )
                };
                Ok(BinPiece {
                    name,
                    bin: 0,
                    piece: i,
                    piece_count: parts.len(),
                    col: part.col,
                    row: part.row,
                    solid: plan_carve_baseplate_to_cells(
                        &mut program,
                        whole,
                        p,
                        &cells,
                        &part.cells,
                    )?,
                })
            })
            .collect::<Result<_, ModelError>>()?;
        let outputs = pieces.iter().map(|piece| piece.solid).collect();
        return Ok(PieceProgram {
            program: program.finish(outputs),
            pieces,
        });
    }

    let bins: Vec<(usize, &LogicalBin)> = p
        .bins
        .iter()
        .enumerate()
        .filter(|(_, bin)| !bin.cells.is_empty())
        .collect();
    let mut out = Vec::new();
    for (ord, (bi, bin)) in bins.iter().enumerate() {
        let parts = partition_cells(&bin.cells, &bin.split_lines);
        let stem = if bins.len() == 1 {
            "gridfinity-bin".to_string()
        } else {
            format!("gridfinity-bin-{}", ord + 1)
        };
        let whole = plan_bin_body(&mut program, p, &bin.cells, &bin.pockets, bin.slope)?;
        for (i, part) in parts.iter().enumerate() {
            out.push(BinPiece {
                name: if parts.len() == 1 {
                    format!("{stem}.stl")
                } else {
                    format!("{stem}-piece-{}-of-{}.stl", i + 1, parts.len())
                },
                bin: *bi,
                piece: i,
                piece_count: parts.len(),
                col: part.col,
                row: part.row,
                solid: plan_carve_to_cells_in(
                    &mut program,
                    whole,
                    p.pitch,
                    &bin.cells,
                    &part.cells,
                )?,
            });
        }
    }
    let outputs = out.iter().map(|piece| piece.solid).collect();
    Ok(PieceProgram {
        program: program.finish(outputs),
        pieces: out,
    })
}
