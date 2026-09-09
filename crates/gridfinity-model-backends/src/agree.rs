//! Building one body through both kernels and checking that the two agree.
//!
//! [`crate::both_kernels`] runs the *same assertions* against each backend
//! independently: it catches a kernel that refuses, or one that gets a shell
//! count wrong. It cannot catch the two of them building **different bodies**
//! that each satisfy those assertions separately -- a wall in the wrong place,
//! a recess a millimetre deep on one side and two on the other, a peg that
//! stands proud on one kernel and flush on the other.
//!
//! This module closes that gap. It builds the same subject through
//! `AnalyticFeatures` and `OcctFeatures` and compares the two **built bodies**
//! through the read-only queries [`FeatureKernel`] already offers: the box each
//! occupies, the material each encloses, and how that material is divided into
//! printable shells.
//!
//! Nothing here tessellates. A mesh is one backend's rendering of a body, and
//! two tessellators meeting the same deflection are entitled to different
//! triangulations of the same surface -- comparing them would measure the
//! tessellators rather than the geometry. The queries below are what the model
//! itself uses to decide a body is the body it asked for, so they are what the
//! two kernels owe each other.
//!
//! A refusal and a disagreement are reported as different failures, because
//! they mean different things: either one kernel could not build the body at
//! all, or both built one and they are not the same body.

use crate::{AnalyticFeatures, OcctFeatures};
use gridfinity_model::Params;
use gridfinity_model::kernel::FeatureKernel;
use gridfinity_model::subbin::SubbinSpec;

/// How far apart the two bodies' extents may sit, in millimetres.
///
/// Both kernels read a bounding box off the surfaces they modelled, and across
/// every fixture in `tests/kernels_agree.rs` they differ by exactly 1e-7 mm --
/// OCCT's tolerance inflation and nothing else. This leaves two orders of
/// magnitude over that, and still catches any real difference in size, which
/// would be microns at the very least.
pub const BOUNDS_EPSILON: f64 = 1e-5;

/// The two volumes may differ by this many mm3 before the fraction applies.
///
/// The two kernels do not measure volume the same way, and this term is that
/// asymmetry rather than any slack in the geometry. OCCT integrates exactly,
/// over the analytic surfaces, with `BRepGProp::VolumeProperties`. The analytic
/// kernel has no closed form: `Shape::volume` sums tetrahedra over its own
/// tessellation at 16 segments per quarter turn, and an *inscribed* polyhedron
/// necessarily falls short of the curved body it approximates.
///
/// So the analytic figure reads low on anything curved, by an amount set by how
/// much filleted edge the body carries and **not** by how big the body is.
/// Measured across the fixtures: 14.7 mm3 on a 4x4 bin of 223,000 mm3, 17.1 mm3
/// on a 1x1 of 16,600 mm3, 32.6 mm3 once a divider doubles the floor-blend runs
/// -- and 1.1 mm3 on a bin with `floor_fillet: 0.0`, which is what identifies
/// the blends as the cause. A purely proportional tolerance would therefore
/// pass large bodies and fail small ones for the very same error.
///
/// The way to tighten this is to refine the analytic kernel's volume
/// tessellation, not to widen the number.
pub const VOLUME_ABSOLUTE_EPSILON: f64 = 60.0;

/// How far apart the volumes may sit beyond [`VOLUME_ABSOLUTE_EPSILON`], as a
/// fraction, so the allowance still grows for a body big enough that the
/// chording above is not the dominant term.
pub const VOLUME_RELATIVE_EPSILON: f64 = 2e-3;

/// One built body, as the kernel-neutral queries describe it.
#[derive(Debug)]
pub struct Geometry {
    pub valid: bool,
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub volume: f64,
    /// Every shell's volume, largest first, so two kernels that enumerate the
    /// same islands in a different order still line up.
    pub shells: Vec<f64>,
}

impl Geometry {
    /// Everything the neutral queries say about `shape`.
    pub fn of<K: FeatureKernel>(shape: &K::Shape) -> Result<Self, String> {
        let bounds = K::bounds(shape)?;
        let mut shells = K::shell_volumes(shape)?;
        shells.sort_by(|a, b| b.partial_cmp(a).expect("a shell volume is a number"));
        Ok(Self {
            valid: K::is_valid(shape)?,
            min: bounds.min,
            max: bounds.max,
            volume: K::volume(shape)?,
            shells,
        })
    }
}

/// What the two kernels made of one subject.
#[derive(Debug)]
pub struct Agreement {
    pub analytic: Geometry,
    pub occt: Geometry,
}

/// Whether two volumes agree, and by how much they miss when they do not.
///
/// The allowance is [`VOLUME_ABSOLUTE_EPSILON`] plus
/// [`VOLUME_RELATIVE_EPSILON`] of the larger, for the reasons set out on those
/// constants: the fixed term absorbs the analytic kernel's chording deficit,
/// which does not scale with the body, and the proportional term takes over
/// once the body is large enough for it to.
fn volume_agrees(a: f64, b: f64) -> (bool, f64, f64) {
    let difference = (a - b).abs();
    let allowed = VOLUME_ABSOLUTE_EPSILON + VOLUME_RELATIVE_EPSILON * a.abs().max(b.abs());
    (difference <= allowed, difference, allowed)
}

impl Agreement {
    /// Panics naming the first thing the two bodies disagree about.
    ///
    /// Ordered widest to narrowest -- validity, then extent, then how the
    /// material is divided, then how much of it there is -- so the message
    /// names the largest true difference rather than a consequence of it.
    pub fn assert_agrees(&self, what: &str) {
        let (a, o) = (&self.analytic, &self.occt);

        assert!(
            a.valid && o.valid,
            "{what}: the body is valid to neither kernel that built it \
             (analytic {}, occt {})",
            a.valid,
            o.valid
        );

        for axis in 0..3 {
            let name = ["x", "y", "z"][axis];
            let (low, high) = (
                (a.min[axis] - o.min[axis]).abs(),
                (a.max[axis] - o.max[axis]).abs(),
            );
            assert!(
                low < BOUNDS_EPSILON && high < BOUNDS_EPSILON,
                "{what}: the two kernels put {name} at {:.6}..{:.6} (analytic) and \
                 {:.6}..{:.6} (occt) -- {:.6} mm and {:.6} mm apart, over the \
                 {BOUNDS_EPSILON} mm allowed",
                a.min[axis],
                a.max[axis],
                o.min[axis],
                o.max[axis],
                low,
                high
            );
        }

        assert_eq!(
            a.shells.len(),
            o.shells.len(),
            "{what}: the analytic kernel divides the body into {} printable shell(s) and OCCT \
             into {} -- {:?} against {:?}",
            a.shells.len(),
            o.shells.len(),
            a.shells,
            o.shells
        );
        for (index, (left, right)) in a.shells.iter().zip(&o.shells).enumerate() {
            let (agrees, off_by, allowed) = volume_agrees(*left, *right);
            assert!(
                agrees,
                "{what}: shell {index} holds {left:.4} mm3 (analytic) and {right:.4} mm3 \
                 (occt), {off_by:.4} mm3 apart and over the {allowed:.4} mm3 allowed"
            );
        }

        let (agrees, off_by, allowed) = volume_agrees(a.volume, o.volume);
        assert!(
            agrees,
            "{what}: the two kernels enclose {:.4} mm3 (analytic) and {:.4} mm3 (occt), \
             {off_by:.4} mm3 apart and over the {allowed:.4} mm3 allowed",
            a.volume, o.volume
        );
    }
}

/// Runs one kernel step, turning a refusal *or a panic* into one reported failure.
///
/// A kernel that never built anything is a different failure from two kernels
/// that disagree, and the message has to say which happened -- otherwise a
/// reader chasing a geometry mismatch is chasing a build that never occurred.
///
/// Panics are caught because a kernel is entitled to assert its own invariants
/// -- `gridfinity-brep`'s tessellator does -- and an assert firing deep in a
/// backend is still that backend declining this body. Catching it names the
/// fixture, which a raw panic does not.
///
/// The panic hook is deliberately left alone. Silencing it would print a
/// tidier failure, but a hook is process-wide while tests run in parallel, so
/// swapping one here suppresses whatever another test is trying to report at
/// the same moment. The backend's own message printing first is the cost of
/// every failure staying legible.
fn attempt<S>(
    what: &str,
    kernel: &str,
    doing: &str,
    build: impl FnOnce() -> Result<S, String>,
) -> S {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(build)) {
        Ok(Ok(shape)) => shape,
        Ok(Err(error)) => {
            panic!("{what}: the {kernel} kernel refused while {doing} it: {error}")
        }
        Err(payload) => {
            let detail = payload
                .downcast_ref::<&str>()
                .map(|s| (*s).to_string())
                .or_else(|| payload.downcast_ref::<String>().cloned())
                .unwrap_or_else(|| "panicked".to_string());
            panic!("{what}: the {kernel} kernel panicked while {doing} it: {detail}")
        }
    }
}

/// Both bodies described, or the kernel that could not describe one named.
///
/// A query is wrapped as carefully as the build. `gridfinity-brep` measures
/// volume over a tessellation, so a body it builds happily can still bring its
/// tessellator down when asked how big it is -- a failure that belongs to this
/// fixture and has to say so.
fn describe<K: FeatureKernel>(what: &str, shape: &K::Shape) -> Geometry {
    attempt(what, K::NAME, "measuring", || Geometry::of::<K>(shape))
}

/// Builds `params` through both kernels and describes each result.
pub fn measure_params(what: &str, params: &Params) -> Agreement {
    use gridfinity_model::gridfinity::try_build_features;
    let a = attempt(what, "analytic", "building", || {
        try_build_features::<AnalyticFeatures>(params).map_err(|e| e.to_string())
    });
    let o = attempt(what, "occt", "building", || {
        try_build_features::<OcctFeatures>(params).map_err(|e| e.to_string())
    });
    Agreement {
        analytic: describe::<AnalyticFeatures>(what, &a),
        occt: describe::<OcctFeatures>(what, &o),
    }
}

/// Builds `spec` through both kernels and describes each result.
pub fn measure_subbin(what: &str, spec: &SubbinSpec) -> Agreement {
    use gridfinity_model::subbin::build_subbin_features;
    let a = attempt(what, "analytic", "building", || {
        build_subbin_features::<AnalyticFeatures>(spec).map_err(|e| e.to_string())
    });
    let o = attempt(what, "occt", "building", || {
        build_subbin_features::<OcctFeatures>(spec).map_err(|e| e.to_string())
    });
    Agreement {
        analytic: describe::<AnalyticFeatures>(what, &a),
        occt: describe::<OcctFeatures>(what, &o),
    }
}

/// Asserts both kernels build the same body from `params`. `what` names the
/// fixture, so a failure says which one disagreed.
pub fn assert_params_agree(what: &str, params: &Params) {
    measure_params(what, params).assert_agrees(what);
}

/// Asserts both kernels build the same insert from `spec`.
pub fn assert_subbin_agree(what: &str, spec: &SubbinSpec) {
    measure_subbin(what, spec).assert_agrees(what);
}
