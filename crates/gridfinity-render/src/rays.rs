//! World-space secondary rays share one hierarchy across camera poses. Store
//! triangle indices while partitioning; copy positions only into the GPU data.

use crate::vertex::VERTEX_STRIDE;
use glam::Vec3;

type Word = [u32; 4];
const TRIANGLE: usize = 3 * VERTEX_STRIDE;

fn corners(vertices: &[f32], index: usize) -> [Vec3; 3] {
    [0, 1, 2].map(|i| Vec3::from_slice(&vertices[index * TRIANGLE + i * VERTEX_STRIDE..]))
}

// Nodes are two words: bounds, escape offset, and triangle count (zero
// for branches). Leaves immediately follow their header, three words per
// triangle. The spare components carry the linear diffuse reflectance.
fn pack(vertices: &[f32], indices: &mut [usize], words: &mut Vec<Word>) {
    let mut lo = Vec3::splat(f32::INFINITY);
    let mut hi = Vec3::splat(f32::NEG_INFINITY);
    let mut first = lo;
    let mut last = hi;
    for &index in indices.iter() {
        let [a, b, c] = corners(vertices, index);
        lo = lo.min(a.min(b).min(c));
        hi = hi.max(a.max(b).max(c));
        let centre = a + b + c;
        first = first.min(centre);
        last = last.max(centre);
    }
    let at = words.len();
    words.push(lo.extend(0.0).to_array().map(f32::to_bits));
    words.push(hi.extend(0.0).to_array().map(f32::to_bits));
    if indices.len() <= 4 {
        words[at + 1][3] = indices.len() as u32;
        for &index in indices.iter() {
            let [a, b, c] = corners(vertices, index);
            let colour = &vertices[index * TRIANGLE + 6..];
            for (v, channel) in [a, b - a, c - a].into_iter().zip(colour) {
                words.push(v.extend(channel.max(0.0).powf(2.2)).to_array().map(f32::to_bits));
            }
        }
    } else {
        let span = last - first;
        let axis = if span.z > span.x.max(span.y) { 2 } else { usize::from(span.y > span.x) };
        let middle = indices.len() / 2;
        let centroid = |i| {
            let [a, b, c] = corners(vertices, i);
            a[axis] + b[axis] + c[axis]
        };
        indices.select_nth_unstable_by(middle, |&i, &j| centroid(i).total_cmp(&centroid(j)));
        let (left, right) = indices.split_at_mut(middle);
        pack(vertices, left, words);
        pack(vertices, right, words);
    }
    words[at][3] = words.len() as u32;
}

pub(super) struct Mesh {
    pub view: wgpu::TextureView,
    words: Vec<Word>,
}

impl Mesh {
    // One centre ray per new pose, without synchronizing a GPU depth readback.
    pub fn focus(&self, eye: Vec3, direction: Vec3, clip: (f32, f32)) -> Option<f32> {
        focus(&self.words, eye, direction, clip)
    }
}

fn focus(words: &[Word], eye: Vec3, direction: Vec3, (near, far): (f32, f32)) -> Option<f32> {
    let xyz = |i: usize| Vec3::from_slice(&words[i].map(f32::from_bits));
    let inv = direction.signum() / direction.abs().max(Vec3::splat(1e-12));
    let mut closest = far;
    let mut i = 0;
    while i < words[0][3] as usize {
        let a = (xyz(i) - eye) * inv;
        let b = (xyz(i + 1) - eye) * inv;
        if a.min(b).max_element().max(near) > a.max(b).min_element().min(closest) {
            i = words[i][3] as usize;
            continue;
        }
        let count = words[i + 1][3];
        i += 2;
        for _ in 0..count {
            let s = eye - xyz(i);
            let ab = xyz(i + 1);
            let ac = xyz(i + 2);
            i += 3;
            let h = direction.cross(ac);
            let det = ab.dot(h);
            if det <= 1e-9 { continue; }
            let u = s.dot(h);
            let q = s.cross(ab);
            let v = direction.dot(q);
            if u < 0.0 || v < 0.0 || u + v > det { continue; }
            let t = ac.dot(q) / det;
            if t >= near { closest = closest.min(t); }
        }
    }
    (closest < far).then_some(closest)
}

pub(super) fn upload(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    vertices: &[f32],
) -> Option<Mesh> {
    let count = vertices.len() / TRIANGLE;
    if count == 0 {
        return None;
    }
    let leaves = count.div_ceil(4).next_power_of_two();
    let capacity = count * 3 + 4 * leaves - 2;
    let limit = device.limits().max_texture_dimension_2d as usize;
    if count * 3 > limit * limit {
        return None;
    }
    let mut words = Vec::with_capacity(capacity);
    let mut indices: Vec<_> = (0..count).collect();
    pack(vertices, &mut indices, &mut words);
    let view = crate::contours::upload_words(device, queue, "secondary ray triangles", &mut words)?;
    Some(Mesh { view, words })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn autofocus_sees_through_a_gap_and_ignores_clipped_faces() {
        let mut vertices = Vec::new();
        for (x, z) in [(0.0, 0.0), (-2.0, 3.0), (2.0, 3.0), (0.0, 4.99), (0.0, 2.0)] {
            for (dx, y) in [(-1.0, -1.0), (1.0, -1.0), (0.0, 1.0)] {
                let mut v = [0.0; VERTEX_STRIDE];
                v[..3].copy_from_slice(&[x + dx, y, z]);
                vertices.extend(v);
            }
        }
        let mut words = Vec::new();
        pack(&vertices, &mut [0, 1, 2, 3, 4], &mut words);
        let at = |x| focus(&words, Vec3::new(x, 0.0, 5.0), -Vec3::Z, (0.1, 10.0));
        assert_eq!(at(0.0), Some(3.0));
        assert_eq!(at(2.0), Some(2.0));
        assert_eq!(at(4.0), None);
    }
}
