//! Scene-dependent glass surfaces share one downsampled, separable blur per frame.
//! A surface is described by a `Glass` preset and composited from that blur:
//! refracted through its own rounded rim, tinted, lit along the lit edge and
//! shaded just inside the unlit one. Filtering and tinting use linear color and
//! presentation encoding follows the output texture format. Every surface samples
//! the scene rather than the surface it sits on, so nesting reads as layering only
//! while each level's tint is the heavier one. The CAD scene and camera are unchanged.

use crate::{
    theme,
    viewport::{Gpu, Renderer, Viewport},
};
use eframe::egui;
use egui_wgpu::{CallbackResources, CallbackTrait, ScreenDescriptor};
use std::sync::{Arc, Mutex};
use wgpu::util::DeviceExt;

#[repr(C)]
#[derive(Clone, Copy, Default, bytemuck::Pod, bytemuck::Zeroable)]
struct Uniform {
    rect: [f32; 4],
    source: [f32; 4],
    tint: [f32; 4],
    optics: [f32; 4],
    glass: [f32; 4],
    shading: [f32; 4],
}

/// How one surface bends, tints and lights the scene behind it. Lengths are
/// logical pixels; the composite scales them by the display's density itself.
#[derive(Clone, Copy)]
pub struct Glass {
    pub radius: u8,
    pub tint: egui::Color32,
    pub strength: f32,
    pub bevel: f32,
    pub refraction: f32,
    pub rim: f32,
    pub inner_shadow: f32,
    pub saturation: f32,
    pub vibrancy: f32,
    pub shadow: egui::Shadow,
}

impl Glass {
    /// Assembles a preset from the parts that vary between them, taking the rim
    /// strength, inner shading and saturation the appearance shares.
    fn preset(
        ctx: &egui::Context,
        radius: u8,
        tint: egui::Color32,
        strength: f32,
        bevel: f32,
        refraction: f32,
        shadow: egui::Shadow,
    ) -> Self {
        assert!(
            (0.0..=1.0).contains(&strength),
            "a glass tint covers between none and all of the backdrop, not {strength}"
        );
        assert!(
            bevel >= refraction,
            "a rim bends the backdrop by at most the width of the band it bends it over, {refraction} over {bevel}"
        );
        let dark = theme::appearance(ctx);
        Self {
            radius,
            tint: theme::color(ctx, tint),
            strength: theme::lerp(
                (strength + theme::LIGHT_TINT_BOOST).min(1.0),
                strength,
                dark,
            ),
            bevel,
            refraction,
            rim: theme::lerp(theme::MATERIAL_LIGHT_EDGE, theme::MATERIAL_DARK_EDGE, dark),
            inner_shadow: theme::MATERIAL_INNER_SHADOW,
            saturation: theme::MATERIAL_SATURATION,
            vibrancy: theme::lerp(
                theme::MATERIAL_LIGHT_VIBRANCY,
                theme::MATERIAL_DARK_VIBRANCY,
                dark,
            ),
            shadow,
        }
    }

    /// The window's own large surfaces: the header and the two side panels.
    pub fn panel(ctx: &egui::Context) -> Self {
        Self::preset(
            ctx,
            theme::PANEL_RADIUS,
            theme::BODY,
            theme::PANEL_TINT,
            theme::MATERIAL_BEVEL,
            theme::MATERIAL_REFRACTION,
            theme::PANEL_SHADOW,
        )
    }

    /// Chrome floating over the 3D view, where there is no dense copy to read
    /// and the scene may carry the surface.
    pub fn chrome(ctx: &egui::Context) -> Self {
        Self::preset(
            ctx,
            theme::TOOLBAR_RADIUS,
            theme::BODY,
            theme::CHROME_TINT,
            theme::MATERIAL_BEVEL,
            theme::MATERIAL_REFRACTION,
            theme::CHROME_SHADOW,
        )
    }

    /// The same surface at another corner radius, which is what a control inset
    /// inside a rounded container takes to stay concentric with it.
    pub fn with_radius(self, radius: u8) -> Self {
        Self { radius, ..self }
    }

    /// The same surface carrying no shadow, for one drawn inside another's rim.
    pub fn flat(self) -> Self {
        Self {
            shadow: egui::Shadow::NONE,
            ..self
        }
    }
}

/// The device and preview renderer every material on one context composites
/// against, recorded so a control can ask for glass without being handed the
/// shell's GPU state.
#[derive(Clone)]
struct Source {
    gpu: Gpu,
    renderer: Arc<Mutex<Renderer>>,
}

/// The context slot the installed source lives in.
fn source_id() -> egui::Id {
    egui::Id::new("glass-source")
}

/// Records the GPU source subsequent `layer` calls on `ctx` composite against.
pub fn install(ctx: &egui::Context, gpu: &Gpu, renderer: &Arc<Mutex<Renderer>>) {
    let source = Source {
        gpu: gpu.clone(),
        renderer: renderer.clone(),
    };
    ctx.data_mut(|data| data.insert_temp(source_id(), source));
}

/// Returns a glass surface covering `rect` in logical screen coordinates, or
/// `None` where no source was installed -- which is every headless test, and
/// the caller's cue to paint an opaque approximation instead.
pub fn layer(ctx: &egui::Context, rect: egui::Rect, glass: Glass) -> Option<egui::Shape> {
    let source: Source = ctx.data(|data| data.get_temp(source_id()))?;
    Some(
        egui_wgpu::Callback::new_paint_callback(
            rect,
            Material {
                gpu: source.gpu,
                renderer: source.renderer,
                rect,
                glass,
                scale: Mutex::new(1.0),
                prepared: Mutex::new(None),
            },
        )
        .into(),
    )
}

struct Prepared {
    pipeline: wgpu::RenderPipeline,
    bind_group: wgpu::BindGroup,
}

struct Targets {
    size: [u32; 2],
    downsampled: wgpu::TextureView,
    horizontal: wgpu::TextureView,
    blurred: wgpu::TextureView,
}

struct Pipelines {
    layout: wgpu::BindGroupLayout,
    composite: wgpu::RenderPipeline,
    downsample: wgpu::RenderPipeline,
    blur: wgpu::RenderPipeline,
    targets: Option<Targets>,
    empty: wgpu::TextureView,
    ready: bool,
}

/// Constructs a full-screen pipeline with the supplied entry point and color target.
fn pipeline(
    device: &wgpu::Device,
    layout: &wgpu::PipelineLayout,
    shader: &wgpu::ShaderModule,
    entry: &str,
    format: wgpu::TextureFormat,
    blend: Option<wgpu::BlendState>,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(entry),
        layout: Some(layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some("vs_material"),
            buffers: &[],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some(entry),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format,
                blend,
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        primitive: Default::default(),
        depth_stencil: None,
        multisample: Default::default(),
        multiview_mask: None,
        cache: None,
    })
}

/// Constructs reusable filtering and presentation pipelines for this device.
fn pipelines(device: &wgpu::Device, format: wgpu::TextureFormat) -> Pipelines {
    let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("material-layout"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: false },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: std::num::NonZeroU64::new(size_of::<Uniform>() as u64),
                },
                count: None,
            },
        ],
    });
    let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("material-pipeline-layout"),
        bind_group_layouts: &[Some(&layout)],
        immediate_size: 0,
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("material"),
        source: wgpu::ShaderSource::Wgsl(include_str!("material.wgsl").into()),
    });
    Pipelines {
        composite: pipeline(
            device,
            &pipeline_layout,
            &shader,
            "fs_material",
            format,
            Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
        ),
        downsample: pipeline(
            device,
            &pipeline_layout,
            &shader,
            "fs_downsample",
            wgpu::TextureFormat::Rgba8Unorm,
            None,
        ),
        blur: pipeline(
            device,
            &pipeline_layout,
            &shader,
            "fs_blur",
            wgpu::TextureFormat::Rgba8Unorm,
            None,
        ),
        layout,
        targets: None,
        empty: target(device, [1, 1]),
        ready: false,
    }
}

/// Allocates one linear-color blur attachment at the requested physical dimensions.
fn target(device: &wgpu::Device, size: [u32; 2]) -> wgpu::TextureView {
    device
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("material-blur-target"),
            size: wgpu::Extent3d {
                width: size[0],
                height: size[1],
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        })
        .create_view(&Default::default())
}

/// Binds a source texture and immutable parameters without sampler feature requirements.
fn bind(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
    source: &wgpu::TextureView,
    uniform: Uniform,
) -> wgpu::BindGroup {
    let buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("material-uniform"),
        contents: bytemuck::bytes_of(&uniform),
        usage: wgpu::BufferUsages::UNIFORM,
    });
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("material-bind-group"),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(source),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: buffer.as_entire_binding(),
            },
        ],
    })
}

/// Records a full-target filtering pass into the supplied command encoder.
fn filter(
    encoder: &mut wgpu::CommandEncoder,
    target: &wgpu::TextureView,
    pipeline: &wgpu::RenderPipeline,
    bind_group: &wgpu::BindGroup,
) {
    let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
        label: Some("material-filter"),
        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
            view: target,
            resolve_target: None,
            depth_slice: None,
            ops: wgpu::Operations {
                load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                store: wgpu::StoreOp::Store,
            },
        })],
        depth_stencil_attachment: None,
        timestamp_writes: None,
        occlusion_query_set: None,
        multiview_mask: None,
    });
    pass.set_pipeline(pipeline);
    pass.set_bind_group(0, bind_group, &[]);
    pass.draw(0..3, 0..1);
}

impl Pipelines {
    /// Converts the display-gamma scene into a shared linear, separably blurred texture.
    fn prepare_blur(
        &mut self,
        device: &wgpu::Device,
        source: &wgpu::TextureView,
        viewport: Viewport,
        scale: f32,
    ) -> wgpu::CommandBuffer {
        let size = [
            (viewport.width as u32).div_ceil(theme::MATERIAL_DOWNSAMPLE),
            (viewport.height as u32).div_ceil(theme::MATERIAL_DOWNSAMPLE),
        ];
        if self
            .targets
            .as_ref()
            .is_none_or(|targets| targets.size != size)
        {
            self.targets = Some(Targets {
                size,
                downsampled: target(device, size),
                horizontal: target(device, size),
                blurred: target(device, size),
            });
        }
        let targets = self
            .targets
            .as_ref()
            .expect("blur targets match the current viewport");
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("material-blur"),
        });
        let uniform = Uniform {
            rect: [0.0, 0.0, size[0] as f32, size[1] as f32],
            ..Default::default()
        };
        filter(
            &mut encoder,
            &targets.downsampled,
            &self.downsample,
            &bind(device, &self.layout, source, uniform),
        );
        for (direction, input, output, span, resolution) in [
            (
                [1.0, 0.0],
                &targets.downsampled,
                &targets.horizontal,
                viewport.width,
                size[0],
            ),
            (
                [0.0, 1.0],
                &targets.horizontal,
                &targets.blurred,
                viewport.height,
                size[1],
            ),
        ] {
            let sigma = theme::MATERIAL_BLUR * scale * resolution as f32 / span as f32;
            assert!(
                sigma > 0.0 && sigma.is_finite(),
                "material blur has positive finite sigma, got {sigma}"
            );
            let parameters = Uniform {
                optics: [direction[0], direction[1], sigma, 0.0],
                ..uniform
            };
            filter(
                &mut encoder,
                output,
                &self.blur,
                &bind(device, &self.layout, input, parameters),
            );
        }
        self.ready = true;
        encoder.finish()
    }
}

struct Material {
    gpu: Gpu,
    renderer: Arc<Mutex<Renderer>>,
    rect: egui::Rect,
    glass: Glass,
    scale: Mutex<f32>,
    prepared: Mutex<Option<Prepared>>,
}

impl Material {
    /// The uniform this surface composites with, given the physical rectangle
    /// the backdrop covers and the display's density. A surface with no scene
    /// behind it takes the tint alone and bends nothing, so a frame that has
    /// not yet rendered the preview still paints the window.
    fn uniform(&self, backdrop: Option<Viewport>, scale: f32) -> Uniform {
        assert!(
            scale > 0.0 && scale.is_finite(),
            "a material composites at a positive pixel density, not {scale}"
        );
        let tint = self.glass.tint.to_normalized_gamma_f32();
        Uniform {
            rect: [
                self.rect.left() * scale,
                self.rect.top() * scale,
                self.rect.width() * scale,
                self.rect.height() * scale,
            ],
            source: backdrop.map_or([0.0, 0.0, 1.0, 1.0], |v| {
                [v.x as f32, v.y as f32, v.width as f32, v.height as f32]
            }),
            tint: [
                tint[0],
                tint[1],
                tint[2],
                if backdrop.is_some() {
                    self.glass.strength
                } else {
                    1.0
                },
            ],
            optics: [
                f32::from(self.glass.radius) * scale,
                if self.gpu.format.is_srgb() { 1.0 } else { 0.0 },
                self.glass.rim,
                scale,
            ],
            glass: [
                self.glass.bevel * scale,
                if backdrop.is_some() {
                    self.glass.refraction * scale
                } else {
                    0.0
                },
                self.glass.inner_shadow,
                self.glass.saturation,
            ],
            shading: [self.glass.vibrancy, 0.0, 0.0, 0.0],
        }
    }
}

impl CallbackTrait for Material {
    /// Invalidates the shared blur before any surface begins its finish-prepare phase.
    fn prepare(
        &self,
        device: &wgpu::Device,
        _queue: &wgpu::Queue,
        screen: &ScreenDescriptor,
        _encoder: &mut wgpu::CommandEncoder,
        resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        *self
            .scale
            .lock()
            .expect("material density lock is available") = screen.pixels_per_point;
        if resources.get::<Pipelines>().is_none() {
            resources.insert(pipelines(device, self.gpu.format));
        }
        resources
            .get_mut::<Pipelines>()
            .expect("material pipelines were initialized")
            .ready = false;
        Vec::new()
    }

    /// Blurs the prepared scene once, then binds the shared blur for this surface.
    fn finish_prepare(
        &self,
        device: &wgpu::Device,
        _queue: &wgpu::Queue,
        _encoder: &mut wgpu::CommandEncoder,
        resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let scene = self
            .renderer
            .lock()
            .expect("preview renderer lock is available")
            .presentation();
        let pipeline = resources
            .get_mut::<Pipelines>()
            .expect("material pipelines were initialized");
        let scale = *self
            .scale
            .lock()
            .expect("material density lock is available");
        let mut commands = Vec::new();
        if let Some((source, viewport)) = scene.as_ref() {
            if !pipeline.ready {
                commands.push(pipeline.prepare_blur(device, source, *viewport, scale));
            }
        }
        let backdrop = scene.map(|(_, viewport)| viewport);
        let blurred = match (backdrop, pipeline.targets.as_ref()) {
            (Some(_), Some(targets)) => &targets.blurred,
            _ => &pipeline.empty,
        };
        let bind_group = bind(
            device,
            &pipeline.layout,
            blurred,
            self.uniform(backdrop, scale),
        );
        *self
            .prepared
            .lock()
            .expect("material resources lock is available") = Some(Prepared {
            pipeline: pipeline.composite.clone(),
            bind_group,
        });
        commands
    }

    /// Composites the rounded material into its physical viewport below egui
    /// content, clipped to whatever scroll area or panel encloses it.
    fn paint(
        &self,
        info: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        _resources: &CallbackResources,
    ) {
        let prepared = self
            .prepared
            .lock()
            .expect("material resources lock is available");
        let Some(prepared) = prepared.as_ref() else {
            return;
        };
        let clip = info.clip_rect_in_pixels();
        if clip.width_px <= 0 || clip.height_px <= 0 {
            return;
        }
        let viewport = info.viewport_in_pixels();
        pass.set_viewport(
            viewport.left_px as f32,
            viewport.top_px as f32,
            viewport.width_px as f32,
            viewport.height_px as f32,
            0.0,
            1.0,
        );
        pass.set_scissor_rect(
            clip.left_px.max(0) as u32,
            clip.top_px.max(0) as u32,
            clip.width_px as u32,
            clip.height_px as u32,
        );
        pass.set_pipeline(&prepared.pipeline);
        pass.set_bind_group(0, &prepared.bind_group, &[]);
        pass.draw(0..3, 0..1);
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    use std::future::Future;
    use std::task::{Context, Poll, Wake, Waker};

    /// Side of every fixture texture, in pixels.
    const SIZE: u32 = 128;
    /// Row pitch of a readback of one, which wgpu requires be 256-aligned.
    const STRIDE: u32 = SIZE * 4;

    struct ThreadWake(std::thread::Thread);
    impl Wake for ThreadWake {
        fn wake(self: Arc<Self>) {
            self.0.unpark();
        }
    }

    /// Polls GPU setup on the calling thread until the requested resource is available.
    fn block_on<T>(future: impl Future<Output = T>) -> T {
        let waker = Waker::from(Arc::new(ThreadWake(std::thread::current())));
        let mut context = Context::from_waker(&waker);
        let mut future = std::pin::pin!(future);
        loop {
            match future.as_mut().poll(&mut context) {
                Poll::Ready(value) => return value,
                Poll::Pending => std::thread::park(),
            }
        }
    }

    /// Creates a square texture for a render/readback fixture.
    fn texture(device: &wgpu::Device, format: wgpu::TextureFormat) -> wgpu::Texture {
        device.create_texture(&wgpu::TextureDescriptor {
            label: Some("material-test"),
            size: wgpu::Extent3d {
                width: SIZE,
                height: SIZE,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::COPY_SRC
                | wgpu::TextureUsages::COPY_DST
                | wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        })
    }

    /// The uniform a fixture composites with: the whole texture as both surface
    /// and backdrop, no tint, no rim, no bend, and vibrancy that changes nothing.
    fn probe(srgb: bool) -> Uniform {
        Uniform {
            rect: [0.0, 0.0, SIZE as f32, SIZE as f32],
            source: [0.0, 0.0, SIZE as f32, SIZE as f32],
            tint: [0.0; 4],
            optics: [16.0, if srgb { 1.0 } else { 0.0 }, 0.0, 1.0],
            glass: [8.0, 0.0, 0.0, 1.0],
            shading: [1.0, 0.0, 0.0, 0.0],
        }
    }

    /// The same uniform over a surface inset `inset` pixels on every side, so a
    /// rim effect is measurable away from the texture's own border.
    fn inset_probe(srgb: bool, inset: f32) -> Uniform {
        Uniform {
            rect: [
                inset,
                inset,
                SIZE as f32 - 2.0 * inset,
                SIZE as f32 - 2.0 * inset,
            ],
            ..probe(srgb)
        }
    }

    /// A flat mid grey, for the colour-management fixtures.
    fn grey() -> Vec<u8> {
        [128, 128, 128, 255].repeat((SIZE * SIZE) as usize)
    }

    /// A left-to-right ramp, whose value at a pixel says where the backdrop was
    /// sampled -- which is what makes a displacement measurable.
    fn ramp() -> Vec<u8> {
        (0..SIZE * SIZE)
            .flat_map(|index| {
                let value = ((index % SIZE) * 2) as u8;
                [value, value, value, 255]
            })
            .collect()
    }

    /// A hard black-to-white edge down the middle, for the blur fixtures.
    fn edge() -> Vec<u8> {
        (0..SIZE * SIZE)
            .flat_map(|index| {
                let value = if index % SIZE < SIZE / 2 { 0 } else { 255 };
                [value, value, value, 255]
            })
            .collect()
    }

    /// Uploads one RGBA fixture, blurs it, composites the material with
    /// `uniform` and reads the result back as RGBA rows.
    fn render(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        pipelines: &mut Pipelines,
        source: &wgpu::Texture,
        output: &wgpu::Texture,
        pixels: &[u8],
        uniform: Uniform,
    ) -> Vec<u8> {
        queue.write_texture(
            source.as_image_copy(),
            pixels,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(STRIDE),
                rows_per_image: Some(SIZE),
            },
            source.size(),
        );
        let source_view = source.create_view(&Default::default());
        let blur = pipelines.prepare_blur(
            device,
            &source_view,
            Viewport::new(0, 0, SIZE as i32, SIZE as i32),
            1.0,
        );
        let bind_group = bind(
            device,
            &pipelines.layout,
            &pipelines
                .targets
                .as_ref()
                .expect("blur output exists")
                .blurred,
            uniform,
        );
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("material-test-readback"),
            size: u64::from(SIZE * STRIDE),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut encoder = device.create_command_encoder(&Default::default());
        filter(
            &mut encoder,
            &output.create_view(&Default::default()),
            &pipelines.composite,
            &bind_group,
        );
        encoder.copy_texture_to_buffer(
            output.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(STRIDE),
                    rows_per_image: Some(SIZE),
                },
            },
            output.size(),
        );
        queue.submit([blur, encoder.finish()]);
        let (sender, receiver) = std::sync::mpsc::channel();
        readback
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |result| {
                sender
                    .send(result)
                    .expect("readback receiver remains alive");
            });
        device
            .poll(wgpu::PollType::wait_indefinitely())
            .expect("GPU completes material fixture");
        receiver
            .recv()
            .expect("GPU reports readback completion")
            .expect("material readback succeeds");
        readback.slice(..).get_mapped_range().to_vec()
    }

    /// The four channels of one pixel of a readback.
    fn pixel(bytes: &[u8], x: u32, y: u32) -> [u8; 4] {
        let at = ((y * SIZE + x) * 4) as usize;
        bytes[at..at + 4]
            .try_into()
            .expect("RGBA pixel has four channels")
    }

    #[test]
    fn gpu_material_preserves_color_localizes_rim_and_blurs_live_scene() {
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
        let adapter = block_on(instance.request_adapter(&Default::default()))
            .expect("material verification requires a GPU adapter");
        let (device, queue) = block_on(adapter.request_device(&Default::default()))
            .expect("material verification opens the GPU");
        let source = texture(&device, wgpu::TextureFormat::Rgba8Unorm);
        for format in [
            wgpu::TextureFormat::Rgba8Unorm,
            wgpu::TextureFormat::Rgba8UnormSrgb,
        ] {
            let srgb = format.is_srgb();
            let mut pipelines = pipelines(&device, format);
            let output = texture(&device, format);
            let mut shot = |pixels: &[u8], uniform: Uniform| {
                render(
                    &device,
                    &queue,
                    &mut pipelines,
                    &source,
                    &output,
                    pixels,
                    uniform,
                )
            };

            let plain = shot(&grey(), probe(srgb));
            let center = pixel(&plain, SIZE / 2, SIZE / 2);
            assert!(
                center[..3].iter().all(|&c| (126..=130).contains(&c)),
                "{format:?}: neutral scene brightness survives blur and presentation, got {center:?}"
            );
            assert_eq!(
                pixel(&plain, 0, 0)[3],
                0,
                "rounded corner remains transparent"
            );
            assert_eq!(center[3], 255, "material interior retains coverage");

            let tinted = shot(
                &grey(),
                Uniform {
                    tint: [64.0 / 255.0, 64.0 / 255.0, 64.0 / 255.0, 1.0],
                    ..probe(srgb)
                },
            );
            assert!(
                (62..=66).contains(&pixel(&tinted, SIZE / 2, SIZE / 2)[0]),
                "{format:?}: appearance tint uses the same color encoding as scene content"
            );

            let blurred = shot(&edge(), probe(srgb));
            let line: Vec<u8> = (32..96).map(|x| pixel(&blurred, x, SIZE / 2)[0]).collect();
            assert!(
                line.windows(2).all(|pair| pair[0] <= pair[1]),
                "Gaussian blur creates a monotonic transition without displaced edge copies"
            );
            assert!(
                line[0] < 80 && line[63] > 240,
                "updating the scene refreshes the material instead of reusing stale pixels"
            );
            assert!(
                (175..=200).contains(&line[32]),
                "the midpoint averages black and white in linear light, got {}",
                line[32]
            );

            let inset = 16.0;
            let straight = shot(&ramp(), inset_probe(srgb, inset));
            let bent = shot(
                &ramp(),
                Uniform {
                    glass: [16.0, 14.0, 0.0, 1.0],
                    ..inset_probe(srgb, inset)
                },
            );
            let (near, far) = (inset as u32 + 2, SIZE / 2);
            assert!(
                pixel(&bent, near, far)[0] + 8 < pixel(&straight, near, far)[0],
                "{format:?}: the rim samples the backdrop from outside itself, {} against {}",
                pixel(&bent, near, far)[0],
                pixel(&straight, near, far)[0]
            );
            assert_eq!(
                pixel(&bent, far, far)[0],
                pixel(&straight, far, far)[0],
                "{format:?}: a surface's middle is a bevel's width away from its rim and bends nothing"
            );

            let flat = Uniform {
                tint: [0.5, 0.5, 0.5, 1.0],
                ..inset_probe(srgb, inset)
            };
            let lit = shot(
                &grey(),
                Uniform {
                    optics: [16.0, if srgb { 1.0 } else { 0.0 }, 0.6, 1.0],
                    ..flat
                },
            );
            let top = pixel(&lit, SIZE / 2, inset as u32 + 2)[0];
            let bottom = pixel(&lit, SIZE / 2, SIZE - inset as u32 - 3)[0];
            let middle = pixel(&lit, SIZE / 2, SIZE / 2)[0];
            assert!(
                top > bottom && bottom >= middle,
                "{format:?}: the lit edge outshines the bounce and both outshine the middle, got {top}/{bottom}/{middle}"
            );

            let shaded = shot(
                &grey(),
                Uniform {
                    glass: [12.0, 0.0, 1.0, 1.0],
                    ..flat
                },
            );
            let unlit = pixel(&shaded, SIZE / 2, SIZE - inset as u32 - 3)[0];
            let interior = pixel(&shaded, SIZE / 2, SIZE / 2)[0];
            assert!(
                unlit + 8 < interior,
                "{format:?}: the band inside the unlit rim reads as depth, {unlit} against {interior}"
            );

            let compressed = shot(
                &grey(),
                Uniform {
                    shading: [1.4, 0.0, 0.0, 0.0],
                    ..probe(srgb)
                },
            );
            assert!(
                pixel(&compressed, SIZE / 2, SIZE / 2)[0] + 4 < center[0],
                "{format:?}: a vibrancy above one compresses a bright backdrop under dark ink"
            );
        }
    }

    #[test]
    fn a_surface_with_no_scene_behind_it_paints_its_tint_and_bends_nothing() {
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
        let adapter = block_on(instance.request_adapter(&Default::default()))
            .expect("material verification requires a GPU adapter");
        let (device, queue) = block_on(adapter.request_device(&Default::default()))
            .expect("material verification opens the GPU");
        let format = wgpu::TextureFormat::Rgba8Unorm;
        let mut pipelines = pipelines(&device, format);
        let output = texture(&device, format);
        let uniform = Uniform {
            source: [0.0, 0.0, 1.0, 1.0],
            tint: [64.0 / 255.0, 64.0 / 255.0, 64.0 / 255.0, 1.0],
            ..probe(false)
        };
        let bind_group = bind(&device, &pipelines.layout, &pipelines.empty, uniform);
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("material-empty-readback"),
            size: u64::from(SIZE * STRIDE),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut encoder = device.create_command_encoder(&Default::default());
        filter(
            &mut encoder,
            &output.create_view(&Default::default()),
            &pipelines.composite,
            &bind_group,
        );
        encoder.copy_texture_to_buffer(
            output.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(STRIDE),
                    rows_per_image: Some(SIZE),
                },
            },
            output.size(),
        );
        queue.submit([encoder.finish()]);
        let (sender, receiver) = std::sync::mpsc::channel();
        readback
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |result| {
                sender.send(result).expect("readback receiver remains alive");
            });
        device
            .poll(wgpu::PollType::wait_indefinitely())
            .expect("GPU completes the empty-backdrop fixture");
        receiver
            .recv()
            .expect("GPU reports readback completion")
            .expect("material readback succeeds");
        let rgba = readback.slice(..).get_mapped_range().to_vec();
        let center = pixel(&rgba, SIZE / 2, SIZE / 2);
        assert!(
            (62..=66).contains(&center[0]) && center[3] == 255,
            "a frame that has not yet rendered the preview still paints the surface's own tint, got {center:?}"
        );
    }
}
