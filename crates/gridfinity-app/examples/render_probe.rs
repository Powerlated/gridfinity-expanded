//! Offscreen desktop render capture and synchronized frame timings on the production OCCT preview mesh.

use glam::Vec3;
use gridfinity_render::{Camera, Quality, Renderer, Viewport};
use std::future::Future;
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};
use std::time::Instant;

struct ThreadWake(std::thread::Thread);
impl Wake for ThreadWake {
    /// Wakes the thread polling the GPU initialization future.
    fn wake(self: Arc<Self>) {
        self.0.unpark();
    }
}

/// Polls a native initialization future to completion without an async runtime.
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

/// Renders and waits for one complete production frame, including presentation into an offscreen texture.
fn frame(
    renderer: &mut Renderer,
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    camera: &Camera,
    viewport: Viewport,
    output: &wgpu::TextureView,
) -> f64 {
    let start = Instant::now();
    let scene = renderer.prepare(device, queue, camera, viewport, 0.0);
    let mut encoder = device.create_command_encoder(&Default::default());
    {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("probe presentation"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: output,
                resolve_target: None,
                depth_slice: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        renderer.blit(device, queue, &mut pass, wgpu::TextureFormat::Rgba8Unorm);
    }
    queue.submit([scene, encoder.finish()]);
    device
        .poll(wgpu::PollType::wait_indefinitely())
        .expect("GPU completes the frame");
    start.elapsed().as_secs_f64() * 1000.0
}

/// Writes an RGBA readback as a top-down 32-bit BMP without introducing an image dependency.
fn capture(device: &wgpu::Device, queue: &wgpu::Queue, texture: &wgpu::Texture, path: &str) {
    let (width, height) = (texture.width(), texture.height());
    let stride = (width * 4).div_ceil(256) * 256;
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("capture"),
        size: u64::from(stride * height),
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&Default::default());
    encoder.copy_texture_to_buffer(
        texture.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(stride),
                rows_per_image: None,
            },
        },
        texture.size(),
    );
    queue.submit([encoder.finish()]);
    let (tx, rx) = std::sync::mpsc::channel();
    buffer
        .slice(..)
        .map_async(wgpu::MapMode::Read, move |result| {
            tx.send(result).expect("capture receiver exists")
        });
    device
        .poll(wgpu::PollType::wait_indefinitely())
        .expect("readback completes");
    rx.recv()
        .expect("readback callback runs")
        .expect("readback maps");
    let pixels = buffer.slice(..).get_mapped_range();
    let mut bmp = vec![0u8; 54];
    bmp[..2].copy_from_slice(b"BM");
    bmp[2..6].copy_from_slice(&(54 + width * height * 4).to_le_bytes());
    bmp[10..14].copy_from_slice(&54u32.to_le_bytes());
    bmp[14..18].copy_from_slice(&40u32.to_le_bytes());
    bmp[18..22].copy_from_slice(&width.to_le_bytes());
    bmp[22..26].copy_from_slice(&(-(height as i32)).to_le_bytes());
    bmp[26..28].copy_from_slice(&1u16.to_le_bytes());
    bmp[28..30].copy_from_slice(&32u16.to_le_bytes());
    for row in pixels.chunks_exact(stride as usize) {
        for p in row[..width as usize * 4].chunks_exact(4) {
            bmp.extend_from_slice(&[p[2], p[1], p[0], 255]);
        }
    }
    std::fs::write(path, bmp).expect("capture file is writable");
}

/// Prints the median and 95th percentile synchronized frame duration in milliseconds.
fn report(label: &str, mut times: Vec<f64>) {
    assert!(
        !times.is_empty(),
        "a timing report contains measured frames"
    );
    times.sort_by(f64::total_cmp);
    println!(
        "{label}: median {:.3} ms, p95 {:.3} ms",
        times[times.len() / 2],
        times[(times.len() * 95 / 100).min(times.len() - 1)]
    );
}

/// Renders a bin at each quality and saves the settled image. Set PROBE_STAGES
/// to also inspect the navigation frame and the first few samples of refinement.
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let prefix = args
        .get(1)
        .map(String::as_str)
        .unwrap_or("target/render-baseline");
    let width = args
        .get(2)
        .map(|s| s.parse::<u32>().expect("width is an integer"))
        .unwrap_or(1280);
    let height = args
        .get(3)
        .map(|s| s.parse::<u32>().expect("height is an integer"))
        .unwrap_or(720);
    let cells = args
        .get(4)
        .map(|s| s.parse::<u32>().expect("cells is an integer"))
        .unwrap_or(2);
    let instance =
        wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
    let adapter = block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        ..Default::default()
    }))
    .expect("a graphics adapter is available");
    println!(
        "adapter: {:?}; viewport {width}x{height}; bin {cells}x{cells}",
        adapter.get_info()
    );
    let (device, queue) = block_on(adapter.request_device(&wgpu::DeviceDescriptor::default()))
        .expect("GPU device opens");
    let body =
        gridfinity_model_backends::try_build_occt(&gridfinity_model::Params::rect(cells, cells))
            .expect("fixture builds");
    let mesh = body
        .tessellate(0.16)
        .expect("production preview tessellates");
    let mut vertices = Vec::new();
    gridfinity_render::append_smooth_shaded(
        &mut vertices,
        &mesh.render_buffer(),
        Vec3::ZERO,
        gridfinity_render::color_of(0x65a8dd),
        false,
    );
    println!("triangles: {}", vertices.len() / 30);
    let mut renderer = Renderer::new(&device, &queue, &adapter).expect("renderer initializes");
    renderer.upload(&device, &queue, &vertices);
    let (min, max) = gridfinity_render::bounds_of(&vertices).expect("fixture has bounds");
    let mut camera = Camera::default();
    camera.frame(min, max);
    let viewport = Viewport::new(0, 0, width as i32, height as i32);
    let output = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("probe output"),
        size: wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = output.create_view(&Default::default());
    for quality in [Quality::Low, Quality::Medium, Quality::High] {
        renderer.set_quality(quality);
        for _ in 0..8 {
            frame(&mut renderer, &device, &queue, &camera, viewport, &view);
        }
        let mut orbit = Vec::new();
        for _ in 0..60 {
            camera.yaw += 0.005;
            orbit.push(frame(
                &mut renderer,
                &device,
                &queue,
                &camera,
                viewport,
                &view,
            ));
        }
        report(&format!("{} orbit", quality.name()), orbit);
        let stages = std::env::var_os("PROBE_STAGES").is_some();
        if stages {
            capture(&device, &queue, &output, &format!("{prefix}-{}-orbit.bmp", quality.name()));
        }
        camera.reset_angles();
        let mut settle = Vec::new();
        loop {
            settle.push(frame(
                &mut renderer,
                &device,
                &queue,
                &camera,
                viewport,
                &view,
            ));
            if stages && settle.len() == 4 {
                capture(&device, &queue, &output, &format!("{prefix}-{}-refining.bmp", quality.name()));
            }
            if !renderer.is_accumulating() {
                break;
            }
            assert!(settle.len() <= quality.accumulation_samples(viewport.width, viewport.height) as usize, "static view did not converge");
        }
        report(&format!("{} settle", quality.name()), settle);
        capture(
            &device,
            &queue,
            &output,
            &format!("{prefix}-{}.bmp", quality.name()),
        );
        let idle = (0..30)
            .map(|_| frame(&mut renderer, &device, &queue, &camera, viewport, &view))
            .collect();
        report(&format!("{} idle", quality.name()), idle);
    }
}
