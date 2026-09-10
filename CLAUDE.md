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
        let bin = gridfinity_model_backends::try_build::<K>(&Params::default()).unwrap();
        assert_eq!(K::shell_volumes(&bin).unwrap().len(), 1);
    }
}
```

### And the two must build the *same* body

`gridfinity-model` first emits a kernel-neutral `Program`; the backend crate
executes that same program through either kernel. `both_kernels!` runs the same
assertions against each backend separately. That
cannot catch the two of them building **different** bodies that each satisfy
those assertions — a wall in the wrong place, a recess the wrong depth. So a
fixture that exercises new geometry also belongs in
`crates/gridfinity-model-backends/tests/kernels_agree.rs`, which builds it both
ways and compares the results:

```rust
assert_params_agree("a divided bin", &params);
assert_subbin_agree("a sub-bin insert", &spec);
```

The comparison is `gridfinity_model_backends::agree`. It compares **built
geometry** through the neutral `FeatureKernel` queries — extent, enclosed
volume, and the division into printable shells. It deliberately does not
tessellate: a mesh is one backend's rendering of a body, and two tessellators
meeting the same deflection are entitled to different triangulations of the
same surface, so comparing meshes would measure the tessellators instead.

Epsilons live on the constants in that module, each with the measurement that
set it. Note especially why the volume tolerance carries a fixed term: OCCT
integrates volume exactly, while `gridfinity-brep` sums it over an *inscribed*
tessellation and so reads low by an amount set by how much filleted edge the
body carries rather than by how big it is. Read those doc comments before
touching a number — and prefer making a kernel measure better over widening a
tolerance.

The program records the geometry the caller requested, not a kernel-compatible
approximation. The model does not clamp wall thicknesses, flatten slopes,
reduce fillet radii, or omit blends around inner walls. Fillet edges are named
with semantic selectors and each backend resolves them against its own
topology. `ExtrudeThrough` similarly leaves bounds and clearance to backend
lowering. An impossible request is rejected explicitly; a kernel that cannot
execute a valid request returns its own operation error.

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
2. **The claim cannot be stated neutrally.** The backend crate's
   `FeatureKernel` exposes no face,
   surface or topology query, so a test that reads `gridfinity_brep::topo::Solid`
   internals is analytic by construction — see `tests/kernel_on_a_bin.rs` and the
   two shape tests at the bottom of `tests/subbin.rs`. Say so in a doc comment on
   the test. This is a limit of what the trait can ask, not a kernel excused from
   a check.
3. **The test exists to record a disagreement.** `tests/cross_backend.rs` holds
   cases the analytic kernel refuses and OCCT builds, which is what separates a
   defect in `gridfinity-brep` from a defect in the construction program.

### Known backend gaps

These are execution failures, not permission to rewrite the model program:

- `boolean Cut/Common: interfering arguments require face splitting` — every
  baseplate socket, peg fastener recess and sloped floor, and one piece carve
  in `gridfinity-brep`.
- `triangulation of a 3-loop face is not a tiling` — a wall island inside a
  cavity in `gridfinity-brep` (also recorded in `cross_backend.rs`).
- Post-fuse cavity-floor blends expose additional kernel limits: the analytic
  kernel can reject even the default bin after its pegs are fused, while OCCT
  currently rejects the exact requested blend on divided and sloped floors.
