//! The model's input: what a caller asks the generator for.
//!
//! `Params` is a faithful port of the TypeScript reference's `BinConfig`, and
//! `LogicalBin` is one bin of it -- a polyomino cell set with an optional floor
//! slope, not a rectangle. The rest are the enumerations those two are built
//! from and the two conveniences that spell a rectangular bin out as cells
//! (`rect_cells`) and even divisions out as divider edges
//! (`divisions_to_edges`). The types themselves are plain data with no
//! geometry in them, and a caller may construct any of them directly -- so
//! `Params::validate` is where the asking is checked, and every public builder
//! runs it before planning anything. It refuses a model that states no body:
//! non-finite or out-of-range dimensions, a pitch below `MIN_GRID_PITCH`, zero
//! height units, duplicate cells, coordinates or spans that do not fit `i32`,
//! a pitch too small for the fastener bores actually selected, an empty or
//! non-finite pocket, a degenerate inner wall, and a model with no cells at
//! all.

use super::*;
use crate::error::{ModelError, Stage};
use crate::layout::{GridCell, GridEdge, Orientation, SplitLine};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase"))]
pub enum Mode {
    #[default]
    Bin,
    Baseplate,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SlopeDir {
    #[cfg_attr(feature = "serde", serde(rename = "+x"))]
    PlusX,
    #[cfg_attr(feature = "serde", serde(rename = "-x"))]
    MinusX,
    #[cfg_attr(feature = "serde", serde(rename = "+y"))]
    PlusY,
    #[cfg_attr(feature = "serde", serde(rename = "-y"))]
    MinusY,
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BinSlope {
    #[cfg_attr(feature = "serde", serde(rename = "angle"))]
    pub angle_deg: f64,
    pub dir: SlopeDir,
}

/// One compartment stated outright, as the axis-aligned rectangle its cavity is
/// to be, in the bin's own millimetres from the origin of its cell grid.
///
/// A pocket is the *interior* -- the void, not a claim and not a divider
/// centreline -- so the material between two pockets is whatever they leave
/// between them and needs no wall to be named. Corners are rounded by the bin's
/// own `cavity_corner_radius` and the floor blended by its `floor_fillet`, the
/// same as a walked compartment's.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Pocket {
    pub x: f64,
    pub y: f64,
    pub width: f64,
    pub depth: f64,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase", default))]
pub struct LogicalBin {
    pub cells: Vec<GridCell>,
    pub split_lines: Vec<SplitLine>,
    pub slope: Option<BinSlope>,
    /// The compartments to hollow out, when the caller states them rather than
    /// letting the cell walk derive them. **Empty means the walk**, which is
    /// every hand-drawn bin; non-empty means the bin is solid everywhere these
    /// rectangles are not, which is what a fitted drawer wants -- the space no
    /// object was packed into is material, not an unreachable pocket of air.
    pub pockets: Vec<Pocket>,
}

impl LogicalBin {
    pub fn rect(gx: u32, gy: u32) -> LogicalBin {
        LogicalBin {
            cells: rect_cells(gx, gy),
            ..Default::default()
        }
    }
}

pub fn rect_cells(gx: u32, gy: u32) -> Vec<GridCell> {
    let mut out = Vec::new();
    for x in 0..gx.min(i32::MAX as u32) as i32 {
        for y in 0..gy.min(i32::MAX as u32) as i32 {
            out.push(GridCell { x, y });
        }
    }
    out
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct InnerWall {
    pub x1: f64,
    pub y1: f64,
    pub x2: f64,
    pub y2: f64,
    pub width: f64,
    pub height: Option<f64>,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "camelCase", default))]
pub struct Params {
    pub bins: Vec<LogicalBin>,
    /// The millimetres one grid cell spans, on both axes. `GRID_PITCH` is the
    /// standard and the default; anything else builds a bin of the same shape
    /// on a grid of that size, with every dimension the standard measures from
    /// a cell edge -- the peg profiles, the fastener bores, the baseplate's
    /// reach -- moving with it, and every absolute dimension -- heights, the
    /// outer corner radius, wall thickness -- staying as it is.
    pub pitch: f64,
    pub height_units: u32,
    pub wall_thickness: f64,
    pub cavity_corner_radius: f64,
    /// The rolling-ball radius where a cavity wall meets its floor, in
    /// millimetres, clamped to what the compartment's depth and corners admit.
    ///
    /// It is honoured in compartments that contain no [`InnerWall`]. A blend
    /// cannot run out cleanly against an arbitrary wall junction, so a
    /// compartment an inner wall crosses keeps a square floor and this radius
    /// has no effect there.
    #[cfg_attr(feature = "serde", serde(rename = "innerFilletRadius"))]
    pub floor_fillet: f64,
    pub magnet_holes: bool,
    pub screw_holes: bool,
    pub open_edges: Vec<GridEdge>,
    pub divider_edges: Vec<GridEdge>,
    pub inner_walls: Vec<InnerWall>,
    /// Extra plate millimetres along x, in total: the plate's outline stands
    /// `plate_margin_x / 2` outside the cell grid on the -x and +x sides of the
    /// cell set's bounding rectangle, so the grid stays centred in the plate.
    /// Read only in `Mode::Baseplate`, where it is what makes a plate span the
    /// drawer it is fitted to rather than the whole cells the drawer floors to;
    /// an interior notch of the cell set never grows.
    pub plate_margin_x: f64,
    /// Extra plate millimetres along y, in total, exactly as `plate_margin_x`.
    pub plate_margin_y: f64,
    pub mode: Mode,
}

impl Default for Params {
    fn default() -> Params {
        Params {
            bins: vec![LogicalBin::rect(2, 2)],
            pitch: GRID_PITCH,
            height_units: 3,
            wall_thickness: 1.2,
            cavity_corner_radius: 2.5,
            floor_fillet: 3.0,
            magnet_holes: false,
            screw_holes: false,
            open_edges: Vec::new(),
            divider_edges: Vec::new(),
            inner_walls: Vec::new(),
            plate_margin_x: 0.0,
            plate_margin_y: 0.0,
            mode: Mode::Bin,
        }
    }
}

impl Params {
    /// Checks all caller-controlled values before any sketch or topology work.
    pub fn validate(&self) -> Result<(), ModelError> {
        use std::collections::HashSet;

        let refuse =
            |detail: String| ModelError::new(Stage::InvalidParams, "the parameters", detail);

        for (name, value) in [
            ("pitch", self.pitch),
            ("wall thickness", self.wall_thickness),
            ("cavity corner radius", self.cavity_corner_radius),
            ("floor fillet", self.floor_fillet),
            ("plate margin x", self.plate_margin_x),
            ("plate margin y", self.plate_margin_y),
        ] {
            if !value.is_finite() {
                return Err(refuse(format!("{name} must be finite, got {value}")));
            }
        }
        if self.pitch < MIN_GRID_PITCH {
            return Err(refuse(format!(
                "pitch must be at least {MIN_GRID_PITCH} mm, got {}",
                self.pitch
            )));
        }
        if self.height_units == 0 {
            return Err(refuse("height_units must be at least one".into()));
        }
        if self.wall_thickness < 0.0 || self.cavity_corner_radius < 0.0 || self.floor_fillet < 0.0 {
            return Err(refuse("wall thickness and radii cannot be negative".into()));
        }
        if self.plate_margin_x < 0.0 || self.plate_margin_y < 0.0 {
            return Err(refuse("baseplate margins cannot be negative".into()));
        }
        let fastener_radius = match (self.magnet_holes, self.screw_holes) {
            (true, _) => Some(MAGNET_RADIUS),
            (false, true) => Some(SCREW_RADIUS),
            _ => None,
        };
        if let Some(radius) = fastener_radius {
            let minimum = 2.0 * (FASTENER_EDGE_INSET + radius);
            if self.pitch <= minimum {
                return Err(refuse(format!(
                    "a {} mm pitch is too small for {radius} mm fastener bores; it must exceed {minimum} mm",
                    self.pitch
                )));
            }
        }
        let mut any_cell = false;
        for (bin_index, bin) in self.bins.iter().enumerate() {
            let mut unique = HashSet::with_capacity(bin.cells.len());
            for &cell in &bin.cells {
                any_cell = true;
                if cell.x == i32::MIN
                    || cell.x == i32::MAX
                    || cell.y == i32::MIN
                    || cell.y == i32::MAX
                {
                    return Err(refuse(format!(
                        "bin {bin_index} has a cell coordinate too close to the i32 boundary"
                    )));
                }
                if !unique.insert(cell) {
                    return Err(refuse(format!(
                        "bin {bin_index} contains duplicate cell ({}, {})",
                        cell.x, cell.y
                    )));
                }
            }
            if let Some(slope) = bin.slope {
                if !slope.angle_deg.is_finite() || !(0.0..90.0).contains(&slope.angle_deg) {
                    return Err(refuse(format!(
                        "bin {bin_index} slope angle must be finite and in [0, 90) degrees"
                    )));
                }
            }
            for pocket in &bin.pockets {
                if ![pocket.x, pocket.y, pocket.width, pocket.depth]
                    .into_iter()
                    .all(f64::is_finite)
                    || pocket.width <= 0.0
                    || pocket.depth <= 0.0
                {
                    return Err(refuse(format!(
                        "bin {bin_index} contains a non-finite or empty pocket"
                    )));
                }
            }
        }
        if !any_cell {
            return Err(refuse("a model with no cells has no body".into()));
        }
        let cells = self.bins.iter().flat_map(|bin| &bin.cells);
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (i64::MAX, i64::MIN, i64::MAX, i64::MIN);
        for cell in cells {
            min_x = min_x.min(i64::from(cell.x));
            max_x = max_x.max(i64::from(cell.x));
            min_y = min_y.min(i64::from(cell.y));
            max_y = max_y.max(i64::from(cell.y));
        }
        if max_x - min_x + 1 > i64::from(i32::MAX) || max_y - min_y + 1 > i64::from(i32::MAX) {
            return Err(refuse(
                "the cell-coordinate span is too large to represent".into(),
            ));
        }
        for edge in self.open_edges.iter().chain(&self.divider_edges) {
            if edge.x == i32::MIN || edge.x == i32::MAX || edge.y == i32::MIN || edge.y == i32::MAX
            {
                return Err(refuse(
                    "an edge coordinate is too close to the i32 boundary".into(),
                ));
            }
        }
        for wall in &self.inner_walls {
            if ![wall.x1, wall.y1, wall.x2, wall.y2, wall.width]
                .into_iter()
                .all(f64::is_finite)
                || wall.width <= 0.0
                || wall
                    .height
                    .is_some_and(|height| !height.is_finite() || height <= 0.0)
            {
                return Err(refuse("an inner wall must have finite coordinates, positive width, and positive optional height".into()));
            }
            if wall.x1 == wall.x2 && wall.y1 == wall.y2 {
                return Err(refuse("an inner wall must have distinct endpoints".into()));
            }
        }
        Ok(())
    }

    /// This `Params` written as the Rust literal that rebuilds it, with every
    /// field left at its default omitted.
    ///
    /// The point is that a bin someone is looking at can be turned into a test
    /// without transcribing it. The fuzzer's repro printer emits exactly this --
    /// it calls this function -- so a bin exported from the debugger and a case
    /// the fuzzer shrank arrive in one format, and either can be pasted straight
    /// into a `#[test]`.
    pub fn rust_literal(&self) -> String {
        fn cell_list(cells: &[GridCell]) -> String {
            let cs: Vec<String> = cells
                .iter()
                .map(|c| format!("GridCell {{ x: {}, y: {} }}", c.x, c.y))
                .collect();
            format!("vec![{}]", cs.join(", "))
        }
        fn edge_list(edges: &[GridEdge]) -> String {
            let es: Vec<String> = edges
                .iter()
                .map(|e| {
                    format!(
                        "GridEdge {{ x: {}, y: {}, orientation: Orientation::{:?} }}",
                        e.x, e.y, e.orientation
                    )
                })
                .collect();
            format!("vec![{}]", es.join(", "))
        }

        let d = Params::default();
        let mut f: Vec<String> = Vec::new();

        let bins: Vec<String> = self
            .bins
            .iter()
            .map(|bin| {
                let mut binf: Vec<String> = vec![format!("cells: {}", cell_list(&bin.cells))];
                if !bin.split_lines.is_empty() {
                    let ls: Vec<String> = bin
                        .split_lines
                        .iter()
                        .map(|l| {
                            format!(
                                "SplitLine {{ axis: Axis::{:?}, index: {} }}",
                                l.axis, l.index
                            )
                        })
                        .collect();
                    binf.push(format!("split_lines: vec![{}]", ls.join(", ")));
                }
                if let Some(s) = bin.slope {
                    binf.push(format!(
                        "slope: Some(BinSlope {{ angle_deg: {:?}, dir: SlopeDir::{:?} }})",
                        s.angle_deg, s.dir
                    ));
                }
                if !bin.pockets.is_empty() {
                    let ps: Vec<String> = bin
                        .pockets
                        .iter()
                        .map(|k| {
                            format!(
                                "Pocket {{ x: {:?}, y: {:?}, width: {:?}, depth: {:?} }}",
                                k.x, k.y, k.width, k.depth
                            )
                        })
                        .collect();
                    binf.push(format!("pockets: vec![{}]", ps.join(", ")));
                }
                format!("LogicalBin {{ {}, ..Default::default() }}", binf.join(", "))
            })
            .collect();
        f.push(format!("bins: vec![{}]", bins.join(", ")));

        if self.pitch != d.pitch {
            f.push(format!("pitch: {:?}", self.pitch));
        }
        if self.height_units != d.height_units {
            f.push(format!("height_units: {}", self.height_units));
        }
        for (name, v, dv) in [
            ("wall_thickness", self.wall_thickness, d.wall_thickness),
            (
                "cavity_corner_radius",
                self.cavity_corner_radius,
                d.cavity_corner_radius,
            ),
            ("floor_fillet", self.floor_fillet, d.floor_fillet),
            ("plate_margin_x", self.plate_margin_x, d.plate_margin_x),
            ("plate_margin_y", self.plate_margin_y, d.plate_margin_y),
        ] {
            if v != dv {
                f.push(format!("{name}: {v:?}"));
            }
        }
        if self.magnet_holes {
            f.push("magnet_holes: true".into());
        }
        if self.screw_holes {
            f.push("screw_holes: true".into());
        }
        if self.mode != d.mode {
            f.push(format!("mode: Mode::{:?}", self.mode));
        }
        if !self.open_edges.is_empty() {
            f.push(format!("open_edges: {}", edge_list(&self.open_edges)));
        }
        if !self.divider_edges.is_empty() {
            f.push(format!("divider_edges: {}", edge_list(&self.divider_edges)));
        }
        if !self.inner_walls.is_empty() {
            let ws: Vec<String> = self
                .inner_walls
                .iter()
                .map(|w| {
                    let h = match w.height {
                        Some(h) => format!("Some({h:?})"),
                        None => "None".into(),
                    };
                    format!(
                        "InnerWall {{ x1: {:?}, y1: {:?}, x2: {:?}, y2: {:?}, width: {:?}, \
                         height: {h} }}",
                        w.x1, w.y1, w.x2, w.y2, w.width
                    )
                })
                .collect();
            f.push(format!("inner_walls: vec![{}]", ws.join(", ")));
        }

        let out = format!("Params {{ {}, ..Params::default() }}", f.join(", "));
        // The whole value of this string is that it pastes into a test and
        // compiles. A literal that lost its `bins` or its default tail still
        // looks like a config in a bug report and fails only for whoever tries
        // to use it, long after the bin it described is gone.
        assert!(
            out.starts_with("Params { bins: vec![") && out.ends_with(", ..Params::default() }"),
            "exported config is not a complete Params literal: {out}"
        );
        out
    }

    pub fn rect(gx: u32, gy: u32) -> Params {
        Params {
            bins: vec![LogicalBin::rect(gx, gy)],
            ..Default::default()
        }
    }

    pub fn divisions(mut self, div_x: u32, div_y: u32) -> Params {
        let (gx, gy) = self.grid_extent();
        self.divider_edges = divisions_to_edges(gx, gy, div_x, div_y);
        self
    }

    pub fn grid_extent(&self) -> (u32, u32) {
        let mut mx = 0;
        let mut my = 0;
        for b in &self.bins {
            for c in &b.cells {
                mx = mx.max(c.x + 1);
                my = my.max(c.y + 1);
            }
        }
        (mx.max(0) as u32, my.max(0) as u32)
    }

    pub fn all_cells(&self) -> Vec<GridCell> {
        let mut out = Vec::new();
        for b in &self.bins {
            out.extend(b.cells.iter().copied());
        }
        out
    }

    pub fn total_height(&self) -> f64 {
        BASE_TOTAL_HEIGHT + HEIGHT_PER_UNIT * self.height_units as f64
    }
}

pub fn divisions_to_edges(gx: u32, gy: u32, dx: u32, dy: u32) -> Vec<GridEdge> {
    let mut out = Vec::new();
    if gx >= 2 {
        let n = dx.min(gx - 1) as i32;
        let span = gx as i32;
        for i in 0..n {
            let idx = ((i + 1) as f64 * span as f64 / (n + 1) as f64).round() as i32;
            for y in 0..gy as i32 {
                out.push(GridEdge {
                    x: idx,
                    y,
                    orientation: Orientation::V,
                });
            }
        }
    }
    if gy >= 2 {
        let n = dy.min(gy - 1) as i32;
        let span = gy as i32;
        for i in 0..n {
            let idx = ((i + 1) as f64 * span as f64 / (n + 1) as f64).round() as i32;
            for x in 0..gx as i32 {
                out.push(GridEdge {
                    x,
                    y: idx,
                    orientation: Orientation::H,
                });
            }
        }
    }
    out
}
