pub mod arena;
pub mod camera;
mod contours;
pub mod pipelines;
pub mod quality;
mod rays;
pub mod renderer;
pub mod scene;
pub mod shaders;
pub mod target;
pub mod uniforms;
pub mod vertex;

pub use camera::Camera;
pub use quality::Quality;
pub use renderer::{Renderer, Viewport};
pub use vertex::{
    FLAG_BAD, FLAG_CUT, FLAG_NONE, KERNEL_STRIDE, LINE_STRIDE, VERTEX_STRIDE, append_smooth_shaded,
    bounds_of, color_of,
};
