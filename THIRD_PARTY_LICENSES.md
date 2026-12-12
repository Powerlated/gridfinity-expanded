# Third-party source distributions

## Open CASCADE Technology 8.0.1

`vendor/occt` is an unmodified Git submodule pinned to OCCT 8.0.1. It is
licensed under GNU LGPL 2.1 with the Open CASCADE exception. The authoritative
notices and source are retained in the submodule (`LICENSE_LGPL_21.txt` and
`OCCT_LGPL_EXCEPTION.txt`). Distributions that link OCCT must include those
notices, identify local OCCT modifications, and provide the corresponding OCCT
source/build materials required by the license. This notice is engineering
guidance, not legal advice.

## eframe 0.35.0, egui-wgpu 0.35.0, and winit 0.30.13

`third_party/` contains patched Cargo source distributions needed to route
Emscripten through winit and wgpu's GLES backend. eframe and egui-wgpu are
MIT OR Apache-2.0; winit is Apache-2.0. Their upstream license files and Cargo
metadata are retained, and each patch is described in an
`EMSCRIPTEN_PATCH.md` beside the source.

## Inter 4.1

`crates/gridfinity-app/Inter.ttf` is the unmodified variable Inter face from
Google Fonts, bundled as the window's UI family wherever a local SF Pro face is
not installed. It is licensed under the SIL Open Font License 1.1, retained
verbatim beside it in `crates/gridfinity-app/Inter-OFL.txt`; distributions must
carry that notice with the font. Apple's SF Pro is not redistributed here: it is
read from the machine it is installed on and is untracked by `.gitignore`.

## Poly Haven studio and table

The bundled maps in `crates/gridfinity-render/assets/` derive from two
[CC0 assets](https://polyhaven.com/license):

- [Studio Small 09](https://polyhaven.com/a/studio_small_09) by Sergej Majboroda.
  The two main lights are separated from the studio panorama, which is filtered
  for reflections at six roughness levels.
- [Wood Table 001](https://polyhaven.com/a/wood_table_001) by Dimitrios Savva
  and Rico Cilliers. The color and roughness maps are cropped to a 375 mm
  repeat, blended across the edges and filtered at eleven resolutions.
