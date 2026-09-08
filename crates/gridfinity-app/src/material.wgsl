struct Material {
    rect: vec4<f32>,
    source: vec4<f32>,
    tint: vec4<f32>,
    optics: vec4<f32>,
    glass: vec4<f32>,
    shading: vec4<f32>,
}
@group(0) @binding(0) var backdrop: texture_2d<f32>;
@group(0) @binding(1) var<uniform> material: Material;

const LIGHT: vec2<f32> = vec2<f32>(-0.331, -0.944);
const DISPERSION: f32 = 0.35;
const RIM_SHARPNESS: f32 = 2.5;
const RIM_BOUNCE: f32 = 0.35;
const INNER_DEPTH: f32 = 0.34;
const LUMA: vec3<f32> = vec3<f32>(0.2126, 0.7152, 0.0722);
const SQUIRCLE_N: f32 = 5.0;
const SQUIRCLE_EXTENT: f32 = 1.2;

@vertex
fn vs_material(@builtin(vertex_index) index: u32) -> @builtin(position) vec4<f32> {
    let x = f32((index << 1u) & 2u);
    let y = f32(index & 2u);
    return vec4<f32>(x * 2.0 - 1.0, 1.0 - y * 2.0, 0.0, 1.0);
}

fn srgb_to_linear(value: vec3<f32>) -> vec3<f32> {
    return select(value / 12.92, pow((value + 0.055) / 1.055, vec3<f32>(2.4)), value > vec3<f32>(0.04045));
}

fn linear_to_srgb(value: vec3<f32>) -> vec3<f32> {
    let positive = max(value, vec3<f32>(0.0));
    return select(positive * 12.92, 1.055 * pow(positive, vec3<f32>(1.0 / 2.4)) - 0.055, positive > vec3<f32>(0.0031308));
}

fn mirrored_pixel(pixel: vec2<i32>, size: vec2<i32>) -> vec2<i32> {
    let period = size * 2;
    let wrapped = ((pixel % period) + period) % period;
    return min(wrapped, period - wrapped - 1);
}

fn sample_pixel(pixel: vec2<i32>) -> vec3<f32> {
    return textureLoad(backdrop, mirrored_pixel(pixel, vec2<i32>(textureDimensions(backdrop))), 0).rgb;
}

@fragment
fn fs_downsample(@builtin(position) position: vec4<f32>) -> @location(0) vec4<f32> {
    let step = vec2<f32>(textureDimensions(backdrop)) / material.rect.zw;
    let origin = (position.xy - 0.5) * step;
    var sum = vec3<f32>(0.0);
    for (var y = 0; y < 4; y += 1) {
        for (var x = 0; x < 4; x += 1) {
            let at = origin + (vec2<f32>(f32(x), f32(y)) + 0.5) * step / 4.0;
            sum += srgb_to_linear(sample_pixel(vec2<i32>(at)));
        }
    }
    return vec4<f32>(sum / 16.0, 1.0);
}

@fragment
fn fs_blur(@builtin(position) position: vec4<f32>) -> @location(0) vec4<f32> {
    let sigma = material.optics.z;
    let radius = i32(ceil(sigma * 3.0));
    var sum = vec3<f32>(0.0);
    var weight = 0.0;
    for (var tap = -radius; tap <= radius; tap += 1) {
        let w = exp(-f32(tap * tap) / (2.0 * sigma * sigma));
        sum += sample_pixel(vec2<i32>(position.xy) + vec2<i32>(material.optics.xy) * tap) * w;
        weight += w;
    }
    return vec4<f32>(sum / weight, 1.0);
}

fn sample_blurred(uv: vec2<f32>) -> vec3<f32> {
    let at = uv * vec2<f32>(textureDimensions(backdrop)) - 0.5;
    let pixel = vec2<i32>(floor(at));
    let fraction = fract(at);
    return mix(mix(sample_pixel(pixel), sample_pixel(pixel + vec2<i32>(1, 0)), fraction.x),
        mix(sample_pixel(pixel + vec2<i32>(0, 1)), sample_pixel(pixel + vec2<i32>(1, 1)), fraction.x), fraction.y);
}

/// Signed distance from a point to a rectangle with continuous corners placed at
/// the origin, negative inside and zero on the boundary. A corner is the quarter
/// of the quintic superellipse `|dx/a|^N + |dy/a|^N = 1`, the same curve
/// `squircle.rs` paints every control's outline along; outside its two axes the
/// boundary is straight and the distance is exact. Within a corner the implicit
/// form has no closed-form distance, so it is divided by its own gradient, which
/// is a first-order estimate and exact on the boundary itself -- the only place
/// the coverage, bevel and rim read it. Every point outside the four corner
/// quadrants takes the straight run's exact distance instead.
fn squircle_box(offset: vec2<f32>, half: vec2<f32>, reach: f32) -> f32 {
    let q = abs(offset) - half + reach;
    if reach <= 0.0 {
        return max(q.x, q.y);
    }
    if min(q.x, q.y) <= 0.0 {
        return max(q.x, q.y) - reach;
    }
    let m = q / reach;
    let implicit = pow(m.x, SQUIRCLE_N) + pow(m.y, SQUIRCLE_N) - 1.0;
    let slope = SQUIRCLE_N * vec2<f32>(pow(m.x, SQUIRCLE_N - 1.0), pow(m.y, SQUIRCLE_N - 1.0)) / reach;
    let rate = length(slope);
    if rate <= 0.0 {
        return -reach;
    }
    return implicit / rate;
}

/// Unit outward gradient of `squircle_box` at the same point, taken in closed
/// form so a corner and a straight run agree on the direction the rim faces.
fn squircle_gradient(offset: vec2<f32>, half: vec2<f32>, reach: f32) -> vec2<f32> {
    let q = abs(offset) - half + reach;
    if reach > 0.0 && min(q.x, q.y) > 0.0 {
        let m = q / reach;
        let slope = vec2<f32>(pow(m.x, SQUIRCLE_N - 1.0), pow(m.y, SQUIRCLE_N - 1.0));
        if length(slope) > 0.0 {
            return sign(offset) * normalize(slope);
        }
    }
    if q.x > q.y {
        return sign(offset) * vec2<f32>(1.0, 0.0);
    }
    return sign(offset) * vec2<f32>(0.0, 1.0);
}

@fragment
fn fs_material(@builtin(position) position: vec4<f32>) -> @location(0) vec4<f32> {
    let size = material.rect.zw;
    let half = size * 0.5;
    let offset = position.xy - material.rect.xy - half;
    let reach = min(material.optics.x * SQUIRCLE_EXTENT, min(size.x, size.y) * 0.5);
    let distance = squircle_box(offset, half, reach);
    let coverage = 1.0 - smoothstep(-0.75, 0.75, distance);
    if coverage <= 0.0 { discard; }

    let gradient = squircle_gradient(offset, half, reach);
    let bevel = max(material.glass.x, 1.0);
    let lens = clamp(1.0 + distance / bevel, 0.0, 1.0);
    let uv = (position.xy - material.source.xy) / material.source.zw;
    let push = gradient * (material.glass.y * lens * lens) / material.source.zw;
    var backdrop = sample_blurred(uv + push);
    if material.glass.y > 0.0 {
        backdrop.r = sample_blurred(uv + push * (1.0 + DISPERSION)).r;
        backdrop.b = sample_blurred(uv + push * (1.0 - DISPERSION)).b;
    }

    let luma = dot(backdrop, LUMA);
    let vibrant = max(mix(vec3<f32>(luma), backdrop, material.glass.w), vec3<f32>(0.0));
    var rgb = mix(pow(vibrant, vec3<f32>(material.shading.x)), srgb_to_linear(material.tint.rgb), material.tint.a);

    let band = smoothstep(bevel, 0.0, -distance);
    let lobe = dot(gradient, LIGHT);
    let inner = material.glass.z * smoothstep(2.0 * bevel, 0.0, -distance) * (1.0 - max(lobe, 0.0));
    rgb = mix(rgb, rgb * (1.0 - INNER_DEPTH), clamp(inner, 0.0, 1.0));
    let rim = material.optics.z * band
        * (pow(max(lobe, 0.0), RIM_SHARPNESS) + RIM_BOUNCE * pow(max(-lobe, 0.0), RIM_SHARPNESS));
    rgb = mix(rgb, vec3<f32>(1.0), clamp(rim, 0.0, 1.0));

    rgb = select(linear_to_srgb(rgb), rgb, material.optics.y > 0.5);
    return vec4<f32>(rgb * coverage, coverage);
}
