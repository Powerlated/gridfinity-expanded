//! Gridfinity parameter planning and kernel-neutral body construction.

mod baseplate;
mod cavity;
mod opening;
mod outline;
mod params;
mod peg;
mod pieces;
mod program;
mod spec;
mod wall;

use self::baseplate::*;
use self::cavity::*;
use self::opening::*;
use self::outline::*;
pub use self::params::*;
use self::peg::*;
pub use self::pieces::*;
use self::program::*;
pub use self::spec::*;
use self::wall::*;

/// Plans a model as a kernel-neutral construction program.
pub fn plan(p: &Params) -> Result<crate::program::Program, crate::error::ModelError> {
    use crate::error::{ModelError, Stage};
    use crate::program::{Boolean, ProgramBuilder, ShapeId};
    p.validate()?;
    let mut program = ProgramBuilder::new();
    if p.mode == Mode::Baseplate {
        let body = plan_baseplate(&mut program, p)?;
        return Ok(program.finish(vec![body]));
    }
    let mut body: Option<ShapeId> = None;
    for bin in &p.bins {
        if bin.cells.is_empty() {
            continue;
        }
        let one = plan_bin_body(&mut program, p, &bin.cells, &bin.pockets, bin.slope)?;
        body = Some(match body {
            Some(all) => program.boolean(all, one, Boolean::Fuse, "two logical bins"),
            None => one,
        });
    }
    let body = body.ok_or_else(|| {
        ModelError::refused(Stage::EmptyModel, "a model with no cells has no body")
    })?;
    Ok(program.finish(vec![body]))
}
