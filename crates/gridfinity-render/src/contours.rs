//! Boundaries of horizontal top skins, indexed once on mesh upload. The shader
//! queries nearby segments, not triangle edges or a box fitted to the part.

use crate::vertex::VERTEX_STRIDE;
use glam::Vec3;
use std::collections::HashMap;

type Point = [i32; 2];

type Segment = [Vec3; 2];

fn gcd(mut a: i64, mut b: i64) -> i64 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

fn boundaries(vertices: &[f32]) -> Vec<Segment> {
    // Group collinear edges by plane, primitive direction and line offset.
    // Parity cancels internal triangulation, even a long edge facing two short ones.
    let mut lines: HashMap<(i32, i64, i64, i64), Vec<Point>> = HashMap::new();
    for tri in vertices.chunks_exact(3 * VERTEX_STRIDE) {
        let [a, b, c] = [0, VERTEX_STRIDE, 2 * VERTEX_STRIDE].map(|i| Vec3::from_slice(&tri[i..]));
        let z = |p: Vec3| (p.z * 1000.0).round() as i32;
        if z(a) != z(b) || z(a) != z(c) || (b - a).truncate().perp_dot((c - a).truncate()) <= 0.0 {
            continue;
        }
        let xy = |p: Vec3| [(p.x * 1000.0).round() as i32, (p.y * 1000.0).round() as i32];
        let p = [xy(a), xy(b), xy(c)];
        for (u, v) in [(p[0], p[1]), (p[1], p[2]), (p[2], p[0])] {
            if u == v {
                continue;
            }
            let (u, v) = if u < v { (u, v) } else { (v, u) };
            let dx = i64::from(v[0]) - i64::from(u[0]);
            let dy = i64::from(v[1]) - i64::from(u[1]);
            let g = gcd(dx, dy.abs());
            let (dx, dy) = (dx / g, dy / g);
            let offset = dx * i64::from(u[1]) - dy * i64::from(u[0]);
            lines
                .entry((z(a), dx, dy, offset))
                .or_default()
                .extend([u, v]);
        }
    }
    let mut segments = Vec::new();
    for ((z, _, _, _), mut ends) in lines {
        ends.sort_unstable();
        let mut start = None;
        for group in ends.chunk_by(|a, b| a == b) {
            if group.len() % 2 == 0 {
                continue;
            }
            let p = Vec3::new(group[0][0] as f32, group[0][1] as f32, z as f32) * 0.001;
            if let Some(a) = start.take() {
                segments.push([a, p]);
            } else {
                start = Some(p);
            }
        }
    }
    segments
}

// Preorder with an escape index: the WGSL traversal needs no stack. Internal
// nodes hold XY bounds, leaves hold segment endpoints. Both carry a Z interval.
fn pack(edges: &mut [Segment], texels: &mut Vec<[u32; 4]>) {
    let at = texels.len();
    texels.extend([[0; 4]; 2]);
    let (a, b) = if let [edge] = edges {
        (edge[0], edge[1])
    } else {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for &[p, q] in edges.iter() {
            lo = lo.min(p.min(q));
            hi = hi.max(p.max(q));
        }
        let span = hi - lo;
        let axis = if span.z > span.x.max(span.y) {
            2
        } else {
            usize::from(span.y > span.x)
        };
        let mid = edges.len() / 2;
        edges.select_nth_unstable_by(mid, |a, b| {
            (a[0][axis] + a[1][axis]).total_cmp(&(b[0][axis] + b[1][axis]))
        });
        let (left, right) = edges.split_at_mut(mid);
        pack(left, texels);
        pack(right, texels);
        (lo, hi)
    };
    texels[at] = [a.x, a.y, b.x, b.y].map(f32::to_bits);
    texels[at + 1] = [
        a.z.to_bits(),
        b.z.to_bits(),
        texels.len() as u32,
        u32::from(edges.len() == 1),
    ];
}

pub(super) fn upload(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    vertices: &[f32],
) -> Option<wgpu::TextureView> {
    let mut edges = boundaries(vertices);
    if edges.is_empty() {
        return None;
    }
    let mut texels = Vec::with_capacity(4 * edges.len());
    pack(&mut edges, &mut texels);
    upload_words(device, queue, "top skin boundaries", &mut texels)
}

pub(super) fn upload_words(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    texels: &mut Vec<[u32; 4]>,
) -> Option<wgpu::TextureView> {
    let limit = device.limits().max_texture_dimension_2d;
    if texels.is_empty() || texels.len() > limit as usize * limit as usize {
        return None;
    }
    // A power-of-two row pitch turns every hierarchy lookup into a mask
    // and shift. Keep the last row small on ordinary meshes.
    let len = texels.len() as u32;
    let width = len.div_ceil(limit).max(len.min(256)).next_power_of_two().min(limit);
    let height = (texels.len() as u32).div_ceil(width);
    let extent = wgpu::Extent3d {
        width,
        height,
        depth_or_array_layers: 1,
    };
    texels.resize((width * height) as usize, [0; 4]);
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: extent,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba32Uint,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    queue.write_texture(
        texture.as_image_copy(),
        bytemuck::cast_slice(texels),
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(width * 16),
            rows_per_image: None,
        },
        extent,
    );
    Some(texture.create_view(&Default::default()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_unmatched_tessellation_vertex_does_not_print_a_perimeter_across_the_floor() {
        let mut verts = Vec::new();
        for tri in [
            [[0, 0], [2, 0], [0, 2]],
            [[2, 0], [2, 2], [1, 1]],
            [[1, 1], [2, 2], [0, 2]],
        ] {
            for [x, y] in tri {
                let mut v = [0.0; VERTEX_STRIDE];
                v[..3].copy_from_slice(&[x as f32, y as f32, 4.0]);
                verts.extend(v);
            }
        }
        let edges = boundaries(&verts);
        assert_eq!(edges.len(), 4);
        for [a, b] in edges {
            assert!(a.x == b.x || a.y == b.y, "interior diagonal {a:?} -> {b:?}");
            assert_eq!(a.distance(b), 2.0);
        }
    }
}
