# Claude Code guidance for gridfinity-expanded

## Never launch subagents

Do not use the Agent tool in this repository. No `Explore`, no `Plan`, no
`general-purpose`, no forks — not for searching, not for planning, not for
review. Do the work inline with your own tools (`Bash`, `Grep`, `Glob`,
`Read`, `Edit`), even when the task is broad or touches many crates.

## Every test that builds a body runs on both kernels

`gridfinity-model` states a bin, a baseplate and a sub-bin insert in a
kernel-neutral vocabulary — profile, extrude, loft, boolean, fillet — and
`gridfinity-model-backends` answers it two ways: `AnalyticFeatures` over the
in-tree `gridfinity-brep`, and `OcctFeatures` over Open CASCADE. That
neutrality is a claim, and a test that only ever ran on one backend never
checked it.

**So: if a test builds a body, it runs on both kernels.** Write it once with
`both_kernels!` (`crates/gridfinity-model-backends/src/lib.rs`) and it becomes
`name::analytic` and `name::occt`:

```rust
both_kernels! {
    fn a_default_bin_is_one_material_shell<K>() {
        let bin = gridfinity::try_build_features::<K>(&Params::default()).unwrap();
        assert_eq!(K::shell_volumes(&bin).unwrap().len(), 1);
    }
}
```

### Do not make it go green

A kernel that is linked and disagrees **must fail out loud**. When a test fails
on one backend, that is the finding — report it. Never:

- gate the failing half behind `#[cfg(...)]`, `#[ignore]`, or a
  `required-features` entry in `Cargo.toml`;
- pin the test to the kernel that happens to pass;
- loosen a tolerance, weaken an assertion, or narrow a fixture until both agree;
- delete the test.

A red suite that names a real kernel defect is worth more than a green one that
hides it. Fix the kernel, or leave the test failing and say so.

### The only permitted asymmetries

1. **OCCT is not linked.** `both_kernels!` compiles its `::occt` half only under
   `feature = "occt"`, because the stub `Shape` refuses every operation and the
   test would be reporting that refusal rather than anything about the model.
   This is a build configuration, never a test outcome.
2. **The claim cannot be stated neutrally.** `FeatureKernel` exposes no face,
   surface or topology query, so a test that reads `gridfinity_brep::topo::Solid`
   internals is analytic by construction — see `tests/kernel_on_a_bin.rs` and the
   two shape tests at the bottom of `tests/subbin.rs`. Say so in a doc comment on
   the test. This is a limit of what the trait can ask, not a kernel excused from
   a check.
3. **The test exists to record a disagreement.** `tests/cross_backend.rs` holds
   cases the analytic kernel refuses and OCCT builds, which is what separates a
   defect in `gridfinity-brep` from a defect in the construction program.

### Known analytic gaps

Both traced to `gridfinity-brep`, both currently failing on `::analytic`:

- `boolean Cut/Common: interfering arguments require face splitting` — every
  baseplate socket, peg fastener recess and sloped floor, and one piece carve.
- `triangulation of a 3-loop face is not a tiling` — a wall island inside a
  cavity (also recorded in `cross_backend.rs`).
