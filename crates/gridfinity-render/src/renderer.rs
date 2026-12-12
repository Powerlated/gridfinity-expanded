//! Progressive scene rendering, with independent targets for the full-resolution view and filtered floor reflection.

use crate::arena::Arena;
use crate::camera::Camera;
use crate::pipelines::{PREPASS_FORMAT, Pipelines, RESOLVED_FORMAT};
use crate::quality::Quality;
use crate::scene;
use crate::target::{Attachments, Target, supports_float_colour};
use crate::uniforms::{LineUniform, PostUniform, SceneUniform, mat, vec4};
use crate::vertex::{LINE_STRIDE, VERTEX_STRIDE, bounds_of};
use glam::{Mat4, Vec3};

const LINE_WIDTH_PX: f32 = 1.6;
const OCCLUSION_RADIUS_FRACTION: f32 = 0.055;
const OCCLUSION_RADIUS_RANGE: (f32, f32) = (0.5, 9.0);
const OCCLUSION_DEPTH_TOLERANCE_FRACTION: f32 = 0.02;

const FXAA_SAMPLE_LIMIT: u32 = 4;

#[derive(Clone, Copy, PartialEq)]
struct ShadowKey {
    geometry: u64,
    target: u64,
    view_proj: [u32; 16],
}

#[derive(Clone, Copy, PartialEq)]
enum Presentation {
    Scene,
    Resolved,
}

#[derive(Clone, Copy, PartialEq)]
struct AccumulationKey {
    view_proj: [u32; 16],
    viewport: (i32, i32, i32, i32),
    quality: u32,
    generation: u64,
}

fn halton(index: u32, base: u32) -> f32 {
    let mut fraction = 1.0f32;
    let mut result = 0.0f32;
    let mut i = index;
    while i > 0 {
        fraction /= base as f32;
        result += fraction * (i % base) as f32;
        i /= base;
    }
    result
}

fn jitter_offset(sample: u32) -> (f32, f32) {
    (halton(sample + 1, 2) - 0.5, halton(sample + 1, 3) - 0.5)
}

// Shift the pupil parallel to the sensor. A compensating clip-space shift
// cancels parallax exactly at clip.w == focus, not in front of or behind it.
fn lens_sample(projection: Mat4, focus: f32, sample: u32, count: u32) -> (Mat4, Vec3) {
    let right = projection.row(0).truncate().normalize();
    let up = projection.row(1).truncate().normalize();
    let radius = (focus * 0.0055).min(scene::PUPIL_RADIUS_MM);
    let r = radius * ((sample as f32 + 0.5) / count as f32).sqrt();
    let (sin, cos) = (sample as f32 * 2.399_963_1).sin_cos();
    let offset = (right * cos + up * sin) * r;
    let shift = (projection * offset.extend(0.0)).truncate().truncate() / focus;
    let view = Mat4::from_translation(shift.extend(0.0)) * projection * Mat4::from_translation(-offset);
    (view, offset)
}

#[derive(Clone, Copy)]
pub struct Viewport {
    pub x: i32,
    pub y: i32,
    pub width: i32,
    pub height: i32,
}

impl Viewport {
    pub fn new(x: i32, y: i32, width: i32, height: i32) -> Viewport {
        Viewport { x, y, width: width.max(1), height: height.max(1) }
    }

    pub fn aspect(&self) -> f32 {
        self.width as f32 / self.height as f32
    }
}

enum OcclusionView {
    Scene { bounce: bool },
    Reflection,
}

struct Frame {
    level: Quality,
    view_proj: Mat4,
    eye: Vec3,
    time: f32,
    bounds: Option<(Vec3, Vec3)>,
    shadow_view_proj: Option<Mat4>,
    shadow_world_texel: f32,
    has_shadow: bool,
    has_occlusion: bool,
    has_reflection: bool,
    trace: bool,
    floor_presence: f32,
    near_far: (f32, f32),
    layer_lines: f32,
    sample: u32,
    scene_ldr: f32,
}

struct Arenas {
    scene: Arena,
    post: Arena,
    line: Arena,
}

impl Arenas {
    fn reset(&mut self) {
        self.scene.reset();
        self.post.reset();
        self.line.reset();
    }
}

pub struct Renderer {
    pipelines: Pipelines,
    arenas: Arenas,
    vertices: Option<wgpu::Buffer>,
    contours: Option<wgpu::TextureView>,
    rays: Option<crate::rays::Mesh>,
    focus_distance: f32,
    vertex_count: u32,
    lines: Option<wgpu::Buffer>,
    line_count: u32,
    bounds: Option<(Vec3, Vec3)>,
    prepass: Target,
    occlusion_target: Target,
    occlusion_blur: Target,
    reflection_prepass: Target,
    reflection_occlusion: Target,
    reflection: Target,
    reflection_ping: Target,
    reflection_pong: Target,
    shadow: Target,
    underside: Target,
    scene: Target,
    bloom_source: Target,
    bloom_ping: Target,
    bloom_pong: Target,
    resolved: Target,
    accumulation: Target,
    accumulated: u32,
    accumulation_key: Option<AccumulationKey>,
    shadow_key: Option<ShadowKey>,
    generation: u64,
    quality: Quality,
    hdr: bool,
    presented: Option<Viewport>,
    presentation: Presentation,
    render_scale: f32,
    rendered: Option<(i32, i32)>,
}

impl Renderer {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, adapter: &wgpu::Adapter) -> Result<Renderer, String> {
        let hdr = supports_float_colour(adapter);
        let colour_format =
            if hdr { wgpu::TextureFormat::Rgba16Float } else { wgpu::TextureFormat::Rgba8Unorm };
        Ok(Renderer {
            pipelines: Pipelines::new(device, queue, colour_format),
            arenas: Arenas {
                scene: Arena::new(device, "scene-uniforms", size_of::<SceneUniform>()),
                post: Arena::new(device, "post-uniforms", size_of::<PostUniform>()),
                line: Arena::new(device, "line-uniforms", size_of::<LineUniform>()),
            },
            vertices: None,
            contours: None,
            rays: None,
            focus_distance: 0.0,
            vertex_count: 0,
            lines: None,
            line_count: 0,
            bounds: None,
            prepass: Target::new(Attachments::ColourDepth(PREPASS_FORMAT)),
            occlusion_target: Target::new(Attachments::Colour(colour_format)),
            occlusion_blur: Target::new(Attachments::Colour(colour_format)),
            reflection_prepass: Target::new(Attachments::ColourDepth(PREPASS_FORMAT)),
            reflection_occlusion: Target::new(Attachments::Colour(colour_format)),
            reflection: Target::new(Attachments::ColourDepth(colour_format)),
            reflection_ping: Target::new(Attachments::Colour(colour_format)),
            reflection_pong: Target::new(Attachments::Colour(colour_format)),
            shadow: Target::new(Attachments::ShadowDepth),
            underside: Target::new(Attachments::ShadowDepth),
            scene: Target::new(Attachments::ColourDepth(colour_format)),
            bloom_source: Target::new(Attachments::Colour(colour_format)),
            bloom_ping: Target::new(Attachments::Colour(colour_format)),
            bloom_pong: Target::new(Attachments::Colour(colour_format)),
            resolved: Target::new(Attachments::Colour(RESOLVED_FORMAT)),
            accumulation: Target::new(Attachments::Colour(colour_format)),
            accumulated: 0,
            accumulation_key: None,
            shadow_key: None,
            generation: 0,
            quality: Quality::default(),
            hdr,
            presented: None,
            presentation: Presentation::Scene,
            render_scale: 1.0,
            rendered: None,
        })
    }

    pub fn upload(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, verts: &[f32]) {
        self.vertices = write_vertices(device, queue, self.vertices.take(), verts, "mesh");
        self.contours = crate::contours::upload(device, queue, verts);
        self.rays = crate::rays::upload(device, queue, verts);
        self.vertex_count = (verts.len() / VERTEX_STRIDE) as u32;
        self.bounds = bounds_of(verts);
        self.generation = self.generation.wrapping_add(1);
    }

    pub fn upload_lines(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, verts: &[f32]) {
        self.lines = write_vertices(device, queue, self.lines.take(), verts, "line");
        self.line_count = (verts.len() / LINE_STRIDE) as u32;
        self.generation = self.generation.wrapping_add(1);
    }

    pub fn is_empty(&self) -> bool {
        self.vertex_count == 0
    }

    pub fn quality(&self) -> Quality {
        self.quality
    }

    pub fn set_quality(&mut self, level: Quality) {
        self.quality = level;
    }

    pub fn is_accumulating(&self) -> bool {
        let (_, _, width, height) = self.accumulation_key.map_or((0, 0, 0, 0), |key| key.viewport);
        (self.quality.antialias() || self.quality.bloom())
            && self.accumulated < self.quality.accumulation_samples(width, height)
    }

    pub fn is_high_dynamic_range(&self) -> bool {
        self.hdr
    }

    /// The fraction of a viewport's pixels the scene is rasterised at.
    pub fn render_scale(&self) -> f32 {
        self.render_scale
    }

    /// Rasterises the scene at `scale` of the viewport it is blitted into, the
    /// blit stretching it back over the whole rectangle. 1.0 renders every
    /// pixel of the viewport; a caller drawing into a HiDPI viewport passes
    /// less, and pays for the pixels it asks for rather than the ones the
    /// display has.
    pub fn set_render_scale(&mut self, scale: f32) {
        assert!(
            scale > 0.0 && scale <= 1.0,
            "a render scale is a fraction of the viewport, in (0, 1], not {scale}"
        );
        self.render_scale = scale;
    }

    /// The offscreen rectangle the scene is rasterised into for `viewport`:
    /// its size scaled by `render_scale` and never below one pixel, at the
    /// origin, because only the blit knows where the viewport sits on screen.
    fn scene_viewport(&self, viewport: Viewport) -> Viewport {
        let scaled = |n: i32| (n as f32 * self.render_scale).round() as i32;
        Viewport::new(0, 0, scaled(viewport.width), scaled(viewport.height))
    }

    pub fn prepare(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        cam: &Camera,
        viewport: Viewport,
        time: f32,
    ) -> wgpu::CommandBuffer {
        self.arenas.reset();
        let mut encoder =
            device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("scene") });

        let level = self.quality;
        let bounds = self.bounds.filter(|_| self.vertex_count > 0);
        let output = self.scene_viewport(viewport);
        let steady = cam.view_proj(viewport.aspect());
        let posts = level.antialias() || level.bloom();
        let key = AccumulationKey {
            view_proj: steady.to_cols_array().map(f32::to_bits),
            viewport: (viewport.x, viewport.y, output.width, output.height),
            quality: level.index(),
            generation: self.generation,
        };
        let changed = self.accumulation_key != Some(key);
        let samples = level.accumulation_samples(output.width, output.height);
        if changed {
            self.accumulation_key = Some(key);
            self.accumulated = 0;
        } else if posts && self.accumulated >= samples {
            self.presented = Some(viewport);
            return encoder.finish();
        }
        // Keep the first frame pixel-centred for navigation. Every subsequent
        // sample refines all pixels together, including their screen-space history.
        let (width, height) = (output.width, output.height);
        // Small views can be refresh-rate limited. Pair refinements, not navigation
        // frames, and resolve only the visible result. Keep history per sample.
        let batch = if posts && self.accumulated > 0 && width * height <= 800_000 {
            2.min(samples - self.accumulated)
        } else {
            1
        };
        for sample in self.accumulated..self.accumulated + batch {
            let mut eye = cam.eye();
            let mut view_proj = steady;
            if level.depth_of_field() && bounds.is_some() && sample > 0 {
                if sample == 1 {
                    let direction = (cam.target - eye).normalize();
                    self.focus_distance = self
                        .rays
                        .as_ref()
                        .and_then(|mesh| mesh.focus(eye, direction, cam.near_far()))
                        .unwrap_or(cam.distance);
                }
                let (view, offset) =
                    lens_sample(steady, self.focus_distance, sample - 1, samples - 1);
                view_proj = view;
                eye += offset;
            }
            if sample > 0 {
                let (ox, oy) = jitter_offset(sample - 1);
                let shift = Vec3::new(
                    2.0 * ox / output.width as f32,
                    -2.0 * oy / output.height as f32,
                    0.0,
                );
                view_proj = Mat4::from_translation(shift) * view_proj;
            }

            let mut frame = Frame {
                level,
                view_proj,
                eye,
                time,
                bounds,
                shadow_view_proj: bounds.map(|(min, max)| scene::shadow_view_proj(min, max)),
                shadow_world_texel: bounds
                    .map(|(min, max)| {
                        scene::shadow_world_texel(min, max, level.shadow_resolution())
                    })
                    .unwrap_or(0.0),
                has_shadow: false,
                has_occlusion: false,
                has_reflection: false,
                trace: false,
                floor_presence: if bounds.is_some() {
                    scene::floor_presence(cam.pitch)
                } else {
                    0.0
                },
                near_far: cam.near_far(),
                layer_lines: f32::from(level.layer_lines()),
                sample,
                scene_ldr: if posts && self.hdr { 0.0 } else { 1.0 },
            };

            if bounds.is_some() {
                if level.shadow() {
                    frame.has_shadow = self.draw_shadow_map(
                        device,
                        queue,
                        &mut encoder,
                        level,
                        frame.shadow_view_proj,
                    );
                }
                frame.trace =
                    level == Quality::High && self.rays.is_some() && frame.has_shadow && sample > 0;
                if !frame.trace && level.reflection() && frame.floor_presence > 0.0 {
                    frame.has_reflection =
                        self.draw_reflection(device, queue, &mut encoder, &frame, output);
                }
                if level.ambient_occlusion() {
                    let (view_proj, eye) = (frame.view_proj, frame.eye);
                    let bounce = sample > 0;
                    frame.has_occlusion = self.draw_occlusion(
                        device,
                        queue,
                        &mut encoder,
                        &frame,
                        output,
                        &view_proj,
                        eye,
                        OcclusionView::Scene { bounce },
                    );
                }
            }

            if !self.scene.ensure(device, width, height) {
                self.presented = None;
                self.rendered = None;
                return encoder.finish();
            }

            if !posts {
                self.draw_scene(device, queue, &mut encoder, &frame, output);
                self.presented = Some(viewport);
                self.rendered = Some((width, height));
                self.presentation = Presentation::Scene;
                return encoder.finish();
            }

            if !self.accumulation.ensure(device, width, height)
                || !self.resolved.ensure(device, width, height)
            {
                self.presented = None;
                self.rendered = None;
                return encoder.finish();
            }

            self.draw_scene(device, queue, &mut encoder, &frame, output);
            if sample > 0 {
                self.accumulate(device, queue, &mut encoder, width, height, sample);
            }
        }
        let bloom = self.hdr && level.bloom() && self.draw_bloom(device, queue, &mut encoder, level, width, height);
        self.resolve(device, queue, &mut encoder, width, height, bloom);
        self.presented = Some(viewport);
        self.rendered = Some((width, height));
        self.presentation = Presentation::Resolved;
        self.accumulated += batch;
        encoder.finish()
    }

    pub fn blit(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        pass: &mut wgpu::RenderPass<'_>,
        format: wgpu::TextureFormat,
    ) {
        let Some(viewport) = self.presented else { return };
        let Some((rendered_width, rendered_height)) = self.rendered else { return };
        assert!(
            rendered_width > 0 && rendered_height > 0,
            "the scene was rendered into a {rendered_width} x {rendered_height} target, which has no pixels to blit"
        );
        let source = match self.presentation {
            Presentation::Resolved => self.resolved.colour_view(),
            Presentation::Scene => self.scene.colour_view(),
        };
        let Some(source) = source else { return };

        let antialias = self.presentation == Presentation::Resolved && self.accumulated > 0
            && self.quality.antialias()
            && self.accumulated <= FXAA_SAMPLE_LIMIT;
        let mut post = PostUniform {
            target_size: [viewport.width as f32, viewport.height as f32],
            origin: [viewport.x as f32, viewport.y as f32],
            source_texel: [1.0 / rendered_width as f32, 1.0 / rendered_height as f32, 0.0, 0.0],
            ..Default::default()
        };
        post.flags[0] = if format.is_srgb() { 1.0 } else { 0.0 };
        let offset = self.arenas.post.push(queue, &post);
        let bind_group = post_bind_group(
            device,
            &self.pipelines,
            &self.arenas.post,
            offset,
            Some(source),
            None,
            None,
            None,
        );
        let pipeline = self.pipelines.blit(device, format, antialias);
        pass.set_viewport(
            viewport.x as f32,
            viewport.y as f32,
            viewport.width as f32,
            viewport.height as f32,
            0.0,
            1.0,
        );
        pass.set_pipeline(pipeline);
        pass.set_bind_group(0, &bind_group, &[]);
        pass.draw(0..3, 0..1);
    }

    fn scene_uniform(
        &self,
        frame: &Frame,
        viewport: Viewport,
        view_proj: &Mat4,
        eye: Vec3,
        scene_ldr: f32,
    ) -> SceneUniform {
        let mut uniform = SceneUniform {
            view_proj: mat(view_proj),
            light_vp: mat(&frame.shadow_view_proj.unwrap_or(Mat4::IDENTITY)),
            eye_time: vec4(eye, frame.time),
            fill_lines: vec4(scene::fill_direction(), frame.layer_lines),
            key_ldr: vec4(scene::key_direction(), scene_ldr),
            viewport: [
                viewport.x as f32,
                viewport.y as f32,
                viewport.width as f32,
                viewport.height as f32,
            ],
            ..Default::default()
        };
        if frame.has_shadow {
            uniform.shadow = [
                1.0 + frame.sample as f32,
                1.0 / frame.level.shadow_resolution().max(1) as f32,
                frame.shadow_world_texel,
                frame.level.shadow_taps() as f32,
            ];
        }
        if let Some((min, max)) = frame.bounds {
            uniform.floor_plane =
                vec4(scene::floor_centre(min, max), scene::floor_radius(min, max));
        }
        uniform
    }

    fn draw_shadow_map(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        level: Quality,
        view_proj: Option<Mat4>,
    ) -> bool {
        let Some(view_proj) = view_proj else { return false };
        let size = level.shadow_resolution();
        if !self.shadow.ensure(device, size, size) || !self.underside.ensure(device, size / 2, size / 2) {
            return false;
        }
        let key = ShadowKey {
            geometry: self.generation,
            target: self.shadow.generation(),
            view_proj: view_proj.to_cols_array().map(f32::to_bits),
        };
        if self.shadow_key == Some(key) {
            return true;
        }
        let Some(depth) = self.shadow.depth_view() else { return false };
        let Some(bottom) = self.underside.depth_view() else { return false };
        let Some((min, max)) = self.bounds else { return false };
        let Some(vertices) = self.vertices.as_ref() else { return false };

        // Looking up from below, texture XY follows world XY and depth is
        // clearance above the table in scene diameters, independent of orbit.
        let underside = Mat4::from_scale(Vec3::new(1.0, -1.0, 0.5) / scene::scene_radius(min, max))
            * Mat4::from_translation(-scene::floor_centre(min, max));
        for (label, view, projection) in [("shadow", depth, view_proj), ("underside", bottom, underside)] {
            let uniform = SceneUniform { view_proj: mat(&projection), ..Default::default() };
            let offset = self.arenas.scene.push(queue, &uniform);
            let bind_group = scene_bind_group(
                device, &self.pipelines, &self.arenas.scene, offset, SceneTextures::default(),
            );
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some(label),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.pipelines.shadow);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.set_vertex_buffer(0, vertices.slice(..));
            pass.draw(0..self.vertex_count, 0..1);
        }
        self.shadow_key = Some(key);
        true
    }

    #[allow(clippy::too_many_arguments)]
    /// Renders view-specific normals, depth and occlusion; only the main view reads history and denoises.
    fn draw_occlusion(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        frame: &Frame,
        viewport: Viewport,
        view_proj: &Mat4,
        eye: Vec3,
        view: OcclusionView,
    ) -> bool {
        let Some((min, max)) = frame.bounds else { return false };
        let divisor = frame.level.occlusion_divisor();
        let width = (viewport.width / divisor).max(1);
        let height = (viewport.height / divisor).max(1);

        let (prepass, occlusion) = match view {
            OcclusionView::Scene { .. } => (&mut self.prepass, &mut self.occlusion_target),
            OcclusionView::Reflection => (&mut self.reflection_prepass, &mut self.reflection_occlusion),
        };
        let bounce = matches!(view, OcclusionView::Scene { bounce: true });
        let denoise = matches!(view, OcclusionView::Scene { .. });
        if !prepass.ensure(device, width, height)
            || !occlusion.ensure(device, width, height)
            || (denoise && !self.occlusion_blur.ensure(device, width, height))
        {
            return false;
        }
        let Some(vertices) = self.vertices.as_ref() else { return false };

        let prepass_uniform =
            SceneUniform { view_proj: mat(view_proj), ..Default::default() };
        let prepass_offset = self.arenas.scene.push(queue, &prepass_uniform);
        let prepass_bind = scene_bind_group(
            device,
            &self.pipelines,
            &self.arenas.scene,
            prepass_offset,
            SceneTextures::default(),
        );
        {
            let Some(colour) = prepass.colour_view() else { return false };
            let Some(depth) = prepass.depth_view() else { return false };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("depth-normal"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: colour,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.5,
                            g: 0.5,
                            b: 1.0,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.pipelines.depth_normal);
            pass.set_bind_group(0, &prepass_bind, &[]);
            pass.set_vertex_buffer(0, vertices.slice(..));
            pass.draw(0..self.vertex_count, 0..1);
        }

        let radius = (scene::scene_radius(min, max) * OCCLUSION_RADIUS_FRACTION)
            .clamp(OCCLUSION_RADIUS_RANGE.0, OCCLUSION_RADIUS_RANGE.1);
        let mut uniform = PostUniform {
            view_proj: mat(view_proj),
            inv_view_proj: mat(&view_proj.inverse()),
            eye: vec4(eye, 0.0),
            target_size: [width as f32, height as f32],
            near_far: [frame.near_far.0, frame.near_far.1],
            ..Default::default()
        };
        uniform.params[0] = radius;
        uniform.flags[0] = frame.level.occlusion_samples() as f32;
        uniform.flags[1] = frame.sample as f32;
        uniform.flags[2] = if bounce { 1.0 } else { 0.0 };
        let offset = self.arenas.post.push(queue, &uniform);
        {
            let Some(normal) = prepass.colour_view() else { return false };
            let Some(depth) = prepass.depth_view() else { return false };
            let previous =
                if bounce { self.accumulation.colour_view() } else { None };
            let bind_group = post_bind_group(
                device,
                &self.pipelines,
                &self.arenas.post,
                offset,
                None,
                Some(normal),
                previous,
                Some(depth),
            );
            let Some(target) = occlusion.colour_view() else { return false };
            let mut pass = colour_pass(encoder, "occlusion", target, None);
            pass.set_pipeline(&self.pipelines.occlusion);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.draw(0..3, 0..1);
        }

        if !denoise {
            return true;
        }

        let radius = scene::scene_radius(min, max);
        let tolerance = radius * OCCLUSION_DEPTH_TOLERANCE_FRACTION;
        // If even the farthest mesh point is over 100 exponential falloffs
        // away from the clear plane, background taps carry no surface colour.
        let farthest = eye.distance((min + max) * 0.5) + radius;
        let isolated = frame.near_far.1 * 0.99 > farthest + 100.0 * tolerance.max(1e-4);
        for (index, direction) in [(0usize, [1.0f32, 0.0f32]), (1, [0.0, 1.0])] {
            let mut blur = PostUniform {
                target_size: [width as f32, height as f32],
                direction,
                near_far: [frame.near_far.0, frame.near_far.1],
                ..Default::default()
            };
            blur.params[1] = tolerance;
            blur.flags[0] = f32::from(isolated);
            let offset = self.arenas.post.push(queue, &blur);
            let Some(depth) = prepass.depth_view() else { return false };
            let (source, target) = if index == 0 {
                (occlusion.colour_view(), self.occlusion_blur.colour_view())
            } else {
                (self.occlusion_blur.colour_view(), occlusion.colour_view())
            };
            let (Some(source), Some(target)) = (source, target) else { return false };
            let bind_group = post_bind_group(
                device,
                &self.pipelines,
                &self.arenas.post,
                offset,
                Some(source),
                None,
                None,
                Some(depth),
            );
            let mut pass = colour_pass(encoder, "occlusion-blur", target, None);
            pass.set_pipeline(&self.pipelines.bilateral);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.draw(0..3, 0..1);
        }
        true
    }

    /// Renders reflected lighting and occlusion at reduced resolution, preserving gloss width in scene pixels.
    fn draw_reflection(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        frame: &Frame,
        viewport: Viewport,
    ) -> bool {
        let Some((min, _)) = frame.bounds else { return false };
        let divisor = frame.level.reflection_divisor();
        assert!(divisor > 0, "reflection resolution has a positive divisor");
        let width = ((viewport.width + divisor - 1) / divisor).max(1);
        let height = ((viewport.height + divisor - 1) / divisor).max(1);
        let viewport = Viewport::new(0, 0, width, height);
        let mirror = scene::mirror_about_height(min.z);
        let mirrored_view_proj = frame.view_proj * mirror;
        let mirrored_eye = mirror.transform_point3(frame.eye);

        let occluded = frame.level.ambient_occlusion()
            && self.draw_occlusion(
                device,
                queue,
                encoder,
                frame,
                viewport,
                &mirrored_view_proj,
                mirrored_eye,
                OcclusionView::Reflection,
            );

        if !self.reflection.ensure(device, width, height) {
            return false;
        }
        let mut uniform =
            self.scene_uniform(frame, Viewport::new(0, 0, width, height), &mirrored_view_proj, mirrored_eye, 0.0);
        uniform.toggles[0] = if occluded { 1.0 } else { 0.0 };
        uniform.fill_lines[3] = 0.0;
        let offset = self.arenas.scene.push(queue, &uniform);
        {
            let Some(vertices) = self.vertices.as_ref() else { return false };
            let screen = if occluded { self.reflection_occlusion.colour_view() } else { None };
            let shadow = if frame.has_shadow { self.shadow.depth_view() } else { None };
            let bind_group = scene_bind_group(
                device,
                &self.pipelines,
                &self.arenas.scene,
                offset,
                SceneTextures { shadow, screen, ..Default::default() },
            );
            let Some(colour) = self.reflection.colour_view() else { return false };
            let Some(depth) = self.reflection.depth_view() else { return false };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("reflection"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: colour,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.pipelines.mesh_reflection);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.set_vertex_buffer(0, vertices.slice(..));
            pass.draw(0..self.vertex_count, 0..1);
        }

        self.gaussian_blur(
            device,
            queue,
            encoder,
            Source::Reflection,
            width,
            height,
            scene::REFLECTION_GLOSS_RADIUS / divisor as f32,
        )
    }

    fn draw_bloom(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        level: Quality,
        width: i32,
        height: i32,
    ) -> bool {
        let bright = level.bloom_bright_divisor();
        let blur = level.bloom_blur_divisor();
        let (bw, bh) = ((width / bright).max(1), (height / bright).max(1));
        let (gw, gh) = ((width / blur).max(1), (height / blur).max(1));

        if !self.bloom_source.ensure(device, bw, bh) {
            return false;
        }
        let uniform =
            PostUniform { target_size: [bw as f32, bh as f32], ..Default::default() };
        let offset = self.arenas.post.push(queue, &uniform);
        {
            let Some(source) = self.accumulation.colour_view() else { return false };
            let bind_group = post_bind_group(
                device,
                &self.pipelines,
                &self.arenas.post,
                offset,
                Some(source),
                None,
                None,
                None,
            );
            let Some(target) = self.bloom_source.colour_view() else { return false };
            let mut pass = colour_pass(encoder, "bloom-bright", target, None);
            pass.set_pipeline(&self.pipelines.bloom_bright);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.draw(0..3, 0..1);
        }

        self.gaussian_blur(
            device,
            queue,
            encoder,
            Source::Bloom,
            gw,
            gh,
            scene::BLOOM_BLUR_RADIUS,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn gaussian_blur(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        source: Source,
        width: i32,
        height: i32,
        radius: f32,
    ) -> bool {
        let (ping, pong) = match source {
            Source::Reflection => (&mut self.reflection_ping, &mut self.reflection_pong),
            Source::Bloom => (&mut self.bloom_ping, &mut self.bloom_pong),
        };
        if !ping.ensure(device, width, height) || !pong.ensure(device, width, height) {
            return false;
        }
        for (index, direction) in [(0usize, [1.0f32, 0.0f32]), (1, [0.0, 1.0])] {
            let mut uniform = PostUniform {
                target_size: [width as f32, height as f32],
                direction,
                ..Default::default()
            };
            uniform.params[0] = radius;
            let offset = self.arenas.post.push(queue, &uniform);
            let (input, output) = match (source, index) {
                (Source::Reflection, 0) => {
                    (self.reflection.colour_view(), self.reflection_ping.colour_view())
                }
                (Source::Reflection, _) => {
                    (self.reflection_ping.colour_view(), self.reflection_pong.colour_view())
                }
                (Source::Bloom, 0) => {
                    (self.bloom_source.colour_view(), self.bloom_ping.colour_view())
                }
                (Source::Bloom, _) => {
                    (self.bloom_ping.colour_view(), self.bloom_pong.colour_view())
                }
            };
            let (Some(input), Some(output)) = (input, output) else { return false };
            let bind_group = post_bind_group(
                device,
                &self.pipelines,
                &self.arenas.post,
                offset,
                Some(input),
                None,
                None,
                None,
            );
            let mut pass = colour_pass(encoder, "gaussian-blur", output, None);
            pass.set_pipeline(&self.pipelines.gaussian);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.draw(0..3, 0..1);
        }
        true
    }

    fn draw_scene(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        frame: &Frame,
        viewport: Viewport,
    ) {
        let backdrop = self.scene_uniform(frame, viewport, &frame.view_proj, frame.eye, frame.scene_ldr);
        let backdrop_offset = self.arenas.scene.push(queue, &backdrop);

        let mut floor = backdrop;
        floor.toggles[1] = frame.floor_presence;
        floor.toggles[2] = if frame.has_reflection { 1.0 } else { 0.0 };
        let floor_offset = self.arenas.scene.push(queue, &floor);

        let mut mesh = backdrop;
        mesh.toggles[0] = if frame.has_occlusion { 1.0 } else { 0.0 };
        mesh.toggles[1] = f32::from(frame.level == Quality::High && self.contours.is_some());
        mesh.toggles[2] = f32::from(frame.level == Quality::High);
        let mesh_offset = self.arenas.scene.push(queue, &mesh);

        let line = LineUniform {
            view_proj: mat(&frame.view_proj),
            half_vp: [viewport.width as f32 * 0.5, viewport.height as f32 * 0.5],
            width: LINE_WIDTH_PX,
            alpha: 1.0,
            settings: [frame.scene_ldr, 0.0, 0.0, 0.0],
        };
        let near_offset = self.arenas.line.push(queue, &line);
        let far = LineUniform { alpha: 0.22, ..line };
        let far_offset = self.arenas.line.push(queue, &far);

        let shadow = if frame.has_shadow { self.shadow.depth_view() } else { None };
        let reflection =
            if frame.has_reflection { self.reflection_pong.colour_view() } else { None };
        let occlusion = if frame.has_occlusion { self.occlusion_target.colour_view() } else { None };

        let backdrop_bind = scene_bind_group(
            device,
            &self.pipelines,
            &self.arenas.scene,
            backdrop_offset,
            SceneTextures::default(),
        );
        let floor_bind = scene_bind_group(
            device,
            &self.pipelines,
            &self.arenas.scene,
            floor_offset,
            SceneTextures {
                shadow,
                screen: reflection,
                depth: if frame.has_shadow { self.underside.depth_view() } else { None },
                rays: self.rays.as_ref().map(|mesh| &mesh.view),
                ..Default::default()
            },
        );
        let mesh_bind = scene_bind_group(
            device,
            &self.pipelines,
            &self.arenas.scene,
            mesh_offset,
            SceneTextures {
                shadow,
                screen: occlusion,
                contours: self.contours.as_ref(),
                rays: self.rays.as_ref().map(|mesh| &mesh.view),
                ..Default::default()
            },
        );
        let near_bind = line_bind_group(device, &self.pipelines, &self.arenas.line, near_offset);
        let far_bind = line_bind_group(device, &self.pipelines, &self.arenas.line, far_offset);

        // The first sample has unit weight and never reads history.
        let target = if frame.sample == 0 && (frame.level.antialias() || frame.level.bloom()) {
            &self.accumulation
        } else {
            &self.scene
        };
        let Some(colour) = target.colour_view() else { return };
        // The AO prepass already found the closest triangle at each pixel.
        // Diagnostic lines require a separate polygon-offset depth buffer.
        let reuse = frame.has_occlusion && self.line_count == 0 && frame.level.occlusion_divisor() == 1;
        let depth_target = if reuse { &self.prepass } else { &self.scene };
        let Some(depth) = depth_target.depth_view() else { return };
        let variant = usize::from(frame.trace);
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("scene"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: colour,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: depth,
                depth_ops: Some(wgpu::Operations {
                    load: if reuse { wgpu::LoadOp::Load } else { wgpu::LoadOp::Clear(1.0) },
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });

        // Draw opaque surfaces front to back; the floor and backdrop shade
        // only uncovered pixels. Diagnostic edges still see the final depth.
        if let Some(vertices) = self.vertices.as_ref() {
            let biased = self.line_count > 0;
            let meshes = if biased { &self.pipelines.mesh_biased } else { &self.pipelines.mesh };
            pass.set_pipeline(&meshes[variant]);
            pass.set_bind_group(0, &mesh_bind, &[]);
            pass.set_vertex_buffer(0, vertices.slice(..));
            pass.draw(0..self.vertex_count, 0..1);
        }

        if frame.bounds.is_some() {
            pass.set_pipeline(&self.pipelines.floor[variant]);
            pass.set_bind_group(0, &floor_bind, &[]);
            pass.draw(0..4, 0..1);
        }

        pass.set_pipeline(&self.pipelines.backdrop);
        pass.set_bind_group(0, &backdrop_bind, &[]);
        pass.draw(0..3, 0..1);

        if let Some(lines) = self.lines.as_ref() {
            if self.line_count > 0 {
                pass.set_vertex_buffer(0, lines.slice(..));
                pass.set_pipeline(&self.pipelines.line_near);
                pass.set_bind_group(0, &near_bind, &[]);
                pass.draw(0..self.line_count, 0..1);
                pass.set_pipeline(&self.pipelines.line_far);
                pass.set_bind_group(0, &far_bind, &[]);
                pass.draw(0..self.line_count, 0..1);
            }
        }
    }

    fn accumulate(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        width: i32,
        height: i32,
        sample: u32,
    ) {
        let weight = 1.0 / (sample + 1) as f32;
        let uniform =
            PostUniform { target_size: [width as f32, height as f32], ..Default::default() };
        let offset = self.arenas.post.push(queue, &uniform);
        let Some(source) = self.scene.colour_view() else { return };
        let bind_group = post_bind_group(
            device,
            &self.pipelines,
            &self.arenas.post,
            offset,
            Some(source),
            None,
            None,
            None,
        );
        let Some(target) = self.accumulation.colour_view() else { return };
        let mut pass = colour_pass(encoder, "accumulate", target, Some(wgpu::LoadOp::Load));
        pass.set_pipeline(&self.pipelines.accumulate);
        pass.set_blend_constant(wgpu::Color {
            r: weight as f64,
            g: weight as f64,
            b: weight as f64,
            a: weight as f64,
        });
        pass.set_bind_group(0, &bind_group, &[]);
        pass.draw(0..3, 0..1);
    }

    fn resolve(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        width: i32,
        height: i32,
        bloom: bool,
    ) {
        let mut uniform = PostUniform {
            target_size: [width as f32, height as f32],
            ..Default::default()
        };
        uniform.flags[2] = if bloom { 1.0 } else { 0.0 };
        uniform.flags[3] = if self.hdr { 1.0 } else { 0.0 };
        let offset = self.arenas.post.push(queue, &uniform);

        let Some(source) = self.accumulation.colour_view() else { return };
        let bloom_view = if bloom { self.bloom_pong.colour_view() } else { None };
        let bind_group = post_bind_group(
            device,
            &self.pipelines,
            &self.arenas.post,
            offset,
            Some(source),
            bloom_view,
            None,
            None,
        );
        let Some(target) = self.resolved.colour_view() else { return };
        let mut pass = colour_pass(encoder, "resolve", target, None);
        pass.set_pipeline(&self.pipelines.resolve);
        pass.set_bind_group(0, &bind_group, &[]);
        pass.draw(0..3, 0..1);
    }

    pub fn destroy(&mut self) {
        for target in [
            &mut self.prepass,
            &mut self.occlusion_target,
            &mut self.occlusion_blur,
            &mut self.reflection_prepass,
            &mut self.reflection_occlusion,
            &mut self.reflection,
            &mut self.reflection_ping,
            &mut self.reflection_pong,
            &mut self.shadow,
            &mut self.underside,
            &mut self.scene,
            &mut self.bloom_source,
            &mut self.bloom_ping,
            &mut self.bloom_pong,
            &mut self.resolved,
            &mut self.accumulation,
        ] {
            target.release();
        }
        self.vertices = None;
        self.contours = None;
        self.rays = None;
        self.lines = None;
        self.vertex_count = 0;
        self.line_count = 0;
        self.presented = None;
        self.rendered = None;
        self.accumulation_key = None;
    }
}

#[derive(Clone, Copy)]
enum Source {
    Reflection,
    Bloom,
}

fn colour_pass<'a>(
    encoder: &'a mut wgpu::CommandEncoder,
    label: &str,
    view: &'a wgpu::TextureView,
    load: Option<wgpu::LoadOp<wgpu::Color>>,
) -> wgpu::RenderPass<'a> {
    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
        label: Some(label),
        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
            view,
            depth_slice: None,
            resolve_target: None,
            ops: wgpu::Operations {
                load: load.unwrap_or(wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT)),
                store: wgpu::StoreOp::Store,
            },
        })],
        depth_stencil_attachment: None,
        timestamp_writes: None,
        occlusion_query_set: None,
        multiview_mask: None,
    })
}

#[derive(Default)]
struct SceneTextures<'a> {
    shadow: Option<&'a wgpu::TextureView>,
    screen: Option<&'a wgpu::TextureView>,
    contours: Option<&'a wgpu::TextureView>,
    depth: Option<&'a wgpu::TextureView>,
    rays: Option<&'a wgpu::TextureView>,
}

fn scene_bind_group(
    device: &wgpu::Device,
    pipelines: &Pipelines,
    arena: &Arena,
    offset: u64,
    textures: SceneTextures<'_>,
) -> wgpu::BindGroup {
    let SceneTextures { shadow, screen, contours, depth, rays } = textures;
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("scene"),
        layout: &pipelines.scene_layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: arena.binding(offset, size_of::<SceneUniform>()),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(
                    shadow.unwrap_or(&pipelines.dummy_depth),
                ),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: wgpu::BindingResource::Sampler(&pipelines.shadow_sampler),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: wgpu::BindingResource::TextureView(
                    screen.unwrap_or(&pipelines.dummy_colour),
                ),
            },
            wgpu::BindGroupEntry {
                binding: 4,
                resource: wgpu::BindingResource::Sampler(&pipelines.linear_sampler),
            },
            wgpu::BindGroupEntry {
                binding: 5,
                resource: wgpu::BindingResource::TextureView(contours.unwrap_or(&pipelines.dummy_contours)),
            },
            wgpu::BindGroupEntry {
                binding: 6,
                resource: wgpu::BindingResource::TextureView(depth.unwrap_or(&pipelines.dummy_depth)),
            },
            wgpu::BindGroupEntry {
                binding: 7,
                resource: wgpu::BindingResource::TextureView(rays.unwrap_or(&pipelines.dummy_contours)),
            },
            wgpu::BindGroupEntry {
                binding: 8,
                resource: wgpu::BindingResource::TextureView(&pipelines.studio),
            },
            wgpu::BindGroupEntry {
                binding: 9,
                resource: wgpu::BindingResource::TextureView(&pipelines.table),
            },
            wgpu::BindGroupEntry {
                binding: 10,
                resource: wgpu::BindingResource::Sampler(&pipelines.photo_sampler),
            },
        ],
    })
}

#[allow(clippy::too_many_arguments)]
fn post_bind_group(
    device: &wgpu::Device,
    pipelines: &Pipelines,
    arena: &Arena,
    offset: u64,
    source: Option<&wgpu::TextureView>,
    aux: Option<&wgpu::TextureView>,
    previous: Option<&wgpu::TextureView>,
    depth: Option<&wgpu::TextureView>,
) -> wgpu::BindGroup {
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("post"),
        layout: &pipelines.post_layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: arena.binding(offset, size_of::<PostUniform>()),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(
                    source.unwrap_or(&pipelines.dummy_colour),
                ),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: wgpu::BindingResource::Sampler(&pipelines.linear_sampler),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: wgpu::BindingResource::TextureView(
                    aux.unwrap_or(&pipelines.dummy_colour),
                ),
            },
            wgpu::BindGroupEntry {
                binding: 4,
                resource: wgpu::BindingResource::TextureView(
                    previous.unwrap_or(&pipelines.dummy_colour),
                ),
            },
            wgpu::BindGroupEntry {
                binding: 5,
                resource: wgpu::BindingResource::TextureView(
                    depth.unwrap_or(&pipelines.dummy_depth),
                ),
            },
            wgpu::BindGroupEntry {
                binding: 6,
                resource: wgpu::BindingResource::Sampler(&pipelines.depth_sampler),
            },
        ],
    })
}

fn line_bind_group(
    device: &wgpu::Device,
    pipelines: &Pipelines,
    arena: &Arena,
    offset: u64,
) -> wgpu::BindGroup {
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("line"),
        layout: &pipelines.line_layout,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: arena.binding(offset, size_of::<LineUniform>()),
        }],
    })
}

fn write_vertices(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    existing: Option<wgpu::Buffer>,
    verts: &[f32],
    label: &str,
) -> Option<wgpu::Buffer> {
    if verts.is_empty() {
        return existing;
    }
    let bytes: &[u8] = bytemuck::cast_slice(verts);
    let size = bytes.len() as wgpu::BufferAddress;
    let buffer = match existing {
        Some(buffer) if buffer.size() >= size => buffer,
        _ => device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: size.next_power_of_two(),
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        }),
    };
    queue.write_buffer(&buffer, 0, bytes);
    Some(buffer)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aperture_keeps_the_focal_plane_fixed_and_reverses_parallax_across_it() {
        let camera = Camera::default();
        let pinhole = camera.view_proj(1.6);
        let (lens, _) = lens_sample(pinhole, 80.0, 7, 24);
        let ray = (camera.target - camera.eye()).normalize();
        let shift = |depth: f32| {
            let p = camera.eye() + ray * depth + Vec3::Z.cross(ray) * 5.0;
            (lens.project_point3(p) - pinhole.project_point3(p)).truncate()
        };
        assert!(shift(80.0).length() < 1e-5);
        assert!(shift(40.0).dot(shift(160.0)) < 0.0);
    }
}
