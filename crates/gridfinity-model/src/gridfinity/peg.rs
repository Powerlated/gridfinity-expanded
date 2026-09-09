//! Connector-peg profiles under bins and socket profiles in baseplates.
//!
//! One peg per cell, lofted through three profiles between z=0 and
//! `PEG_HEIGHT`, with `PEG_R_MID` chosen so all three corner arcs share an axis
//! and the chamfers come out as coaxial cones. `peg_profile` draws one ring,
//! and the loft is the whole of a peg: nothing here is welded to the outline
//! above it, because the peg is fused to the body as a solid rather than
//! stitched to it as a surface.

use crate::layout::GridCell;
use gridfinity_sketch::sketch::{Seg, Sketch, ccw_segs};

pub(super) fn peg_profile(c: GridCell, pitch: f64, w: f64, r: f64) -> Vec<Seg> {
    let cx = (c.x as f64 + 0.5) * pitch;
    let cy = (c.y as f64 + 0.5) * pitch;
    ccw_segs(&Sketch::rounded_rect(cx, cy, w, w, r))
}
