# Gridfinity Expanded

A Rust/egui parametric CAD application for designing connected Gridfinity bins and exporting printable parts. The same egui application runs on desktop and in the browser; the browser page is only a canvas host.

The editor supports multiple explicitly selected bins, perimeter openings, full-height internal walls, editable printer-aware cuts, magnet recesses, and M3 recesses. Geometry and interface run in one process on the desktop, and in one WebAssembly instance in the browser. OCCT is being introduced behind the `occt` feature while the legacy analytic kernel remains available during migration.

The default **High** viewport shades 0.20 mm wall layers and 0.42 mm top-surface beads without adding triangles. Perimeters follow the edges of horizontal rims, holes and floors; diagonal skin fills the space between them. Zoom in to see welds and small extrusion variations, or zoom out to see a satin sheen. Studio shadows stay tight at contact and soften with distance. High keeps the full display resolution during navigation and refines lighting and edges across the whole image when the camera stops. Low keeps a smooth preview. These are material cues, not sliced toolpaths, and do not change exported geometry.

The preview places the print on a photographed wood tabletop under light from an HDR studio panorama. Orbit the print to see the studio reflected in the plastic. Up close, fine surface grain breaks up the highlights and the raised tops of adjacent beads hide part of the weld at shallow viewing angles. On ramps and fillets, High also resolves each layer’s horizontal tread and vertical riser. The outer silhouette is still the CAD mesh.

Center the feature you want in focus. High focuses on the first visible surface under the center of the viewport, or the orbit target if the center misses the print. As the image settles, the camera samples a finite aperture so nearby rims can soften while the detail behind them stays sharp.

Medium and High use the clearance under each part to shade the table, so a raised edge casts a softer contact shadow than a foot resting on the surface. Thin, backlit walls also let through a little of the filament color. This is a visual approximation, not a prediction of a particular filament’s opacity.

When the camera stops, High traces glossy reflections, diffuse color bounce and fill-light shadows against the preview mesh, including faces hidden from the camera. Look for walls reflected in the floor of a bin and softer highlights beside dividers. Large windows take longer to settle because each group of pixels samples the full light source. During navigation, or if the mesh exceeds the device’s texture capacity, the viewport uses the studio approximation.

## Development

One cargo workspace, rooted here; every command runs from the repository root.

```sh
cargo run                 # the application
cargo test --workspace    # the suite
```

Required validation commands are documented in [`CLAUDE.md`](./CLAUDE.md).

The OCCT-backed crates are behind the `occt` feature and need OCCT built for the host:

```sh
cmake --preset occt-native
cmake --build --preset occt-native-install
OCCT_ROOT=target/occt-install/native cargo test -p gridfinity-occt --features occt
OCCT_ROOT=target/occt-install/native cargo test -p gridfinity-xt --features occt
```

The browser page is built by its own crate, which links the application, the renderer
and OCCT into a single WebAssembly module and stages the page around it in `dist/`:

```sh
cargo run -p gridfinity-web --release
```

That needs `wasm32-unknown-emscripten`, Emscripten 6.0.5, wasm-bindgen-cli 0.2.126,
CMake and Ninja; it configures and builds the pinned `vendor/occt` submodule on first
use. A local emsdk in `target/emsdk` and wasm-bindgen in `target/tools/bin` are found
automatically. Serve `dist/` with any static file server.

## Fitting a drawer from the command line

The Rust workspace ships one binary, `gridfinity-app`. With no arguments it opens the egui
construction debugger. With `optimize` it fits a drawer headlessly: give it a TOML naming the
drawer's inside measurements and the objects to organise in it, and it packs them, hollows a
compartment for each, splits every body for your printer's bed, writes the geometry, and prints
what it did — packing efficiency, the compartments hollowed, rounding that would not land, and how
many pieces the bed forced.

`--mode` is required and says what to build. `--mode walls` makes the whole drawer **one bin**,
solid everywhere no object was packed and hollowed to a compartment per object. `--mode bins` makes
**one ordinary Gridfinity bin per object**, sized to hold that object's whole quantity as its own
compartments and shaped to the cells its compartments actually reach, with every bin dropping into
the one baseplate. Either way, an object the packer cannot place fails the run rather than being
quietly left out.

```sh
# one binary STL per printable piece, into out/
cargo run -- optimize examples/drawer.toml --mode walls --format stl -o out

# every piece as a body of one Parasolid transmit file, then open it in the debugger
# (.x_t names the format, so --format may be left off)
cargo run -- optimize examples/drawer.toml --mode walls -o drawer.x_t --view

# a Gridfinity bin of its own for every object, fitted and just looked at, writing nothing
cargo run -- optimize examples/drawer-of-bins.toml --mode bins --view
```

`--mode` must be given: the two modes build entirely different sets of parts out of one file.
`-o` names the output and at least one of `-o` and `--view` must be given. `--format` is inferred
from a `.x_t` output and required otherwise, since an STL run writes a directory of one file per
piece.

[`examples/drawer.toml`](./examples/drawer.toml) is a worked `--mode walls` input with every
setting spelled out, and [`examples/drawer-of-bins.toml`](./examples/drawer-of-bins.toml) is a
worked `--mode bins` one. A discrete bin is a whole number of cells on each axis, so the same
drawer holds less as separate bins than it does divided: the first file's object list is more than
`--mode bins` can fit, and the run names the object it ran out of room for rather than dropping
it.

## Geometry documentation

[`CLAUDE.md`](./CLAUDE.md) is the canonical specification and architecture record. It documents the trusted-input contract, shape/wall/cut ownership, solid construction, direct preview, STL export, and printability gates. Normative Gridfinity dimensions live in `crates/gridfinity-model/src/gridfinity/spec.rs`.
