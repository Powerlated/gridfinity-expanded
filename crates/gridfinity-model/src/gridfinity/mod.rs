//! Gridfinity parameter planning and kernel-neutral body construction.

#[path = "baseplate_native.rs"]
mod baseplate_native;
mod cavity;
mod native;
mod opening;
mod outline;
mod params;
mod peg;
#[path = "pieces_native.rs"]
mod pieces_native;
mod spec;
mod wall;

use self::baseplate_native::*;
use self::cavity::*;
use self::native::*;
use self::opening::*;
use self::outline::*;
pub use self::params::*;
use self::peg::*;
pub use self::pieces_native::*;
pub use self::spec::*;
use self::wall::*;

/// Builds a bin using only the public Part-Studio-like feature vocabulary.
pub fn try_build_features<K: crate::kernel::FeatureKernel>(
    p: &Params,
) -> Result<K::Shape, crate::error::ModelError> {
    use crate::error::{ModelError, Stage, Staged};
    use crate::kernel::Boolean;
    p.validate()?;
    if p.mode == Mode::Baseplate {
        return build_baseplate_features::<K>(p);
    }
    let mut body: Option<K::Shape> = None;
    for bin in &p.bins {
        if bin.cells.is_empty() {
            continue;
        }
        let one = build_closed_flat_bin::<K>(p, &bin.cells, &bin.pockets, bin.slope)?;
        body = Some(match body {
            Some(all) => {
                K::boolean(&all, &one, Boolean::Fuse).staged(Stage::Boolean, "two logical bins")?
            }
            None => one,
        });
    }
    body.ok_or_else(|| ModelError::refused(Stage::EmptyModel, "a model with no cells has no body"))
}
