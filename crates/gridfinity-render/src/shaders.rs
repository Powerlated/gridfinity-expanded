use crate::scene;

fn vec3_literal(v: glam::Vec3) -> String {
    format!("vec3<f32>({:.6}, {:.6}, {:.6})", v.x, v.y, v.z)
}

fn constants() -> String {
    let mut out = String::new();
    out.push_str("const PI: f32 = 3.141592653589793;\n");
    out.push_str(&format!("const STUDIO_X: vec3<f32> = {};\n", vec3_literal(scene::STUDIO_X)));
    out.push_str(&format!("const KEY_COLOUR: vec3<f32> = {};\n", vec3_literal(scene::KEY_COLOUR)));
    out.push_str(&format!(
        "const FILL_COLOUR: vec3<f32> = {};\n",
        vec3_literal(scene::FILL_COLOUR)
    ));
    out.push_str(&format!(
        "const BACKDROP_CENTRE: vec3<f32> = {};\n",
        vec3_literal(scene::BACKDROP_CENTRE)
    ));
    out.push_str(&format!(
        "const BACKDROP_EDGE: vec3<f32> = {};\n",
        vec3_literal(scene::BACKDROP_EDGE)
    ));
    out.push_str(&format!(
        "const BACKDROP_FOCUS: vec2<f32> = vec2<f32>({:.4}, {:.4});\n",
        scene::BACKDROP_FOCUS.0,
        scene::BACKDROP_FOCUS.1
    ));
    out.push_str(&format!("const FLOOR_RADIUS_MULTIPLE: f32 = {:.4};\n", scene::FLOOR_RADIUS_MULTIPLE));
    out.push_str(&format!(
        "const FLOOR_FADE_FRACTION: f32 = {:.4};\n",
        scene::FLOOR_FADE_FRACTION
    ));
    out.push_str(&format!("const MATERIAL_ROUGHNESS: f32 = {:.4};\n", scene::MATERIAL_ROUGHNESS));
    out.push_str(&format!("const MATERIAL_F0: f32 = {:.4};\n", scene::MATERIAL_F0));
    out.push_str(&format!(
        "const REFLECTION_STRENGTH: f32 = {:.4};\n",
        scene::REFLECTION_STRENGTH
    ));
    out.push_str(&format!(
        "const CONTACT_SHADOW_STRENGTH: f32 = {:.4};\n",
        scene::CONTACT_SHADOW_STRENGTH
    ));
    out.push_str(&format!(
        "const OCCLUSION_STRENGTH: f32 = {:.4};\n",
        scene::AMBIENT_OCCLUSION_STRENGTH
    ));
    out.push_str(&format!("const EXPOSURE: f32 = {:.4};\n", scene::EXPOSURE));
    out.push_str(&format!(
        "const SHADOW_NORMAL_OFFSET_TEXELS: f32 = {:.4};\n",
        scene::SHADOW_NORMAL_OFFSET_TEXELS
    ));
    out.push_str(&format!("const SHADOW_SLOPE_OFFSET: f32 = {:.4};\n", scene::SHADOW_SLOPE_OFFSET));
    out.push_str(&format!("const BLOOM_THRESHOLD: f32 = {:.4};\n", scene::BLOOM_THRESHOLD));
    out.push_str(&format!("const BLOOM_KNEE: f32 = {:.4};\n", scene::BLOOM_KNEE));
    out.push_str(&format!("const BLOOM_INTENSITY: f32 = {:.4};\n", scene::BLOOM_INTENSITY));
    out.push_str(&format!("const VIGNETTE_STRENGTH: f32 = {:.4};\n", scene::VIGNETTE_STRENGTH));
    out.push_str(&format!("const VIGNETTE_RADIUS: f32 = {:.4};\n", scene::VIGNETTE_RADIUS));
    out.push_str(&format!("const LINE_HDR_GAIN: f32 = {:.4};\n", scene::LINE_HDR_GAIN));
    out.push_str(&format!("const LAYER_HEIGHT: f32 = {:.4};\n", scene::LAYER_HEIGHT));
    out.push_str(&format!("const LAYER_RELIEF: f32 = {:.4};\n", scene::LAYER_RELIEF));
    out.push_str(&format!("const LAYER_FACING_FADE: f32 = {:.4};\n", scene::LAYER_FACING_FADE));
    out.push_str(&format!("const LAYER_SELF_SHADOW: f32 = {:.4};\n", scene::LAYER_SELF_SHADOW));
    out.push_str(&format!(
        "const LAYER_SHADING_HARMONICS: f32 = {:.4};\n",
        scene::LAYER_SHADING_HARMONICS
    ));
    out.push_str(&format!("const TOP_ROAD_SPACING: f32 = {:.4};\n", scene::TOP_ROAD_SPACING));
    out.push_str(&format!("const TOP_ROAD_RELIEF: f32 = {:.4};\n", scene::TOP_ROAD_RELIEF));
    out.push_str(&format!("const GI_BOUNCE_STRENGTH: f32 = {:.4};\n", scene::GI_BOUNCE_STRENGTH));
    out.push_str(&format!(
        "const GI_BOUNCE_HISTORY_CEILING: f32 = {:.4};\n",
        scene::GI_BOUNCE_HISTORY_CEILING
    ));
    out
}

// The nine RGB coefficients below are Studio Small 09 projected onto real
// spherical harmonics, with the clamped cosine band factors 1, 2/3 and 1/4.
// The two directly sampled lights are excluded from both this fit and the
// specular mip chain, so a blocker removes their entire contribution.
const COLOUR_PRELUDE: &str = r#"
const HIGHLIGHT_WHITE_SHIFT: f32 = 8.0;

fn tone_curve(x: f32) -> f32 {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

fn tonemap(colour: vec3<f32>) -> vec3<f32> {
    let x = max(colour, vec3<f32>(0.0)) * EXPOSURE;
    let peak = max(x.r, max(x.g, x.b));
    if (peak <= 1e-5) {
        return vec3<f32>(0.0);
    }
    let mapped = tone_curve(peak);
    let whiten = pow(mapped, HIGHLIGHT_WHITE_SHIFT);
    let hue = x / peak;
    return clamp(mix(hue, vec3<f32>(1.0), whiten) * mapped, vec3<f32>(0.0), vec3<f32>(1.0));
}

fn encode_srgb(c: vec3<f32>) -> vec3<f32> {
    return pow(max(c, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.2));
}

fn decode_srgb(c: vec3<f32>) -> vec3<f32> {
    return pow(max(c, vec3<f32>(0.0)), vec3<f32>(2.2));
}

fn present(linear_colour: vec3<f32>) -> vec3<f32> {
    return encode_srgb(tonemap(linear_colour));
}

fn scene_rgb(linear_colour: vec3<f32>, ldr: f32) -> vec3<f32> {
    return select(linear_colour, present(linear_colour), ldr > 0.5);
}

fn studio_frame(world: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(dot(world, STUDIO_X), dot(world.xy, vec2<f32>(-STUDIO_X.y, STUDIO_X.x)), world.z);
}

fn env_irradiance(world: vec3<f32>) -> vec3<f32> {
    let n = studio_frame(world);
    let e = vec3<f32>(0.166657, 0.142882, 0.138702)
          - vec3<f32>(0.136773, 0.134593, 0.135322) * n.x
          - vec3<f32>(0.072312, 0.072120, 0.071261) * n.y
          + vec3<f32>(0.064708, 0.084046, 0.087624) * n.z
          + vec3<f32>(0.041020, 0.038295, 0.034932) * (n.x * n.y)
          - vec3<f32>(0.041039, 0.040716, 0.040115) * (n.y * n.z)
          - vec3<f32>(0.082840, 0.081160, 0.080804) * (n.x * n.z)
          + vec3<f32>(0.009785, 0.010814, 0.012772) * (n.x * n.x - n.y * n.y)
          - vec3<f32>(0.022858, 0.022619, 0.022853) * (3.0 * n.z * n.z - 1.0);
    return max(e, vec3<f32>(0.0));
}
"#;

// The key uses elliptical GGX. The environment lookup preserves its lobe area
// with a scalar roughness; unit-Fresnel energy is the DFG scale plus bias.
const BRDF_PRELUDE: &str = r#"
fn fresnel_schlick(f0: vec3<f32>, u: f32) -> vec3<f32> {
    return f0 + (vec3<f32>(1.0) - f0) * pow(clamp(1.0 - u, 0.0, 1.0), 5.0);
}

fn env_dfg(roughness: f32, nv: f32) -> vec2<f32> {
    let c0 = vec4<f32>(-1.0, -0.0275, -0.572, 0.022);
    let c1 = vec4<f32>(1.0, 0.0425, 1.04, -0.04);
    let r = roughness * c0 + c1;
    let a004 = min(r.x * r.x, exp2(-9.28 * nv)) * r.x + r.y;
    return vec2<f32>(-1.04, 1.04) * a004 + r.zw;
}

fn env_brdf(f0: vec3<f32>, dfg: vec2<f32>) -> vec3<f32> {
    return f0 * dfg.x + dfg.y;
}

fn energy_compensation(f0: vec3<f32>, dfg: vec2<f32>) -> vec3<f32> {
    return vec3<f32>(1.0) + f0 * (1.0 / max(dfg.x + dfg.y, 1e-4) - 1.0);
}

fn specular_occlusion(nv: f32, ao: f32, roughness: f32) -> f32 {
    return clamp(pow(nv + ao, exp2(-16.0 * roughness - 1.0)) - 1.0 + ao, 0.0, 1.0);
}

fn ibl_specular(radiance: vec3<f32>, f0: vec3<f32>, roughness: f32, nv: f32, ao: f32) -> vec3<f32> {
    let dfg = env_dfg(roughness, nv);
    return radiance
         * env_brdf(f0, dfg)
         * energy_compensation(f0, dfg)
         * specular_occlusion(nv, ao, roughness);
}

fn direct_lobe(
    n: vec3<f32>,
    v: vec3<f32>,
    l: vec3<f32>,
    albedo: vec3<f32>,
    f0: vec3<f32>,
    roughness: f32,
    across: vec3<f32>,
    cross_roughness: f32,
) -> vec3<f32> {
    let nl = max(dot(n, l), 0.0);
    if (nl <= 0.0) {
        return vec3<f32>(0.0);
    }
    let h = normalize(l + v);
    let nv = max(dot(n, v), 1e-4);
    let a = max(roughness * roughness, 1e-3);
    let b = max(cross_roughness * cross_roughness, 1e-3);
    let a2 = a * a;
    let delta = b * b - a2;
    let nh = max(dot(n, h), 0.0);
    let th = dot(across, h);
    let tv = dot(across, v);
    let tl = dot(across, l);
    let denom = 1.0 + nh * nh * (a2 - 1.0) - th * th * delta / (b * b);
    let d = a2 * (a / b) / max(PI * denom * denom, 1e-7);
    let gv = nl * sqrt(a2 + nv * nv * (1.0 - a2) + delta * tv * tv);
    let gl = nv * sqrt(a2 + nl * nl * (1.0 - a2) + delta * tl * tl);
    let vis = 0.5 / max(gv + gl, 1e-5);
    let f = fresnel_schlick(f0, max(dot(v, h), 0.0));
    let specular = d * vis * f;
    let diffuse = (vec3<f32>(1.0) - f) * albedo / PI;
    return (diffuse + specular) * nl;
}
"#;

// Across a squashed bead q runs from -1 to 1. Depth q^4 gives it a broad
// crown and a narrow weld. Box-filter depth and its slope using the integral
// q^5/10 and the difference of endpoint heights, including across a weld.
// On an incline the inscribed layer has run = height * |nz| / |nxy|.
// From the original tangent plane a ray enters this layer at either its
// lower tread or its upright face, whichever comes first. Mirroring Z
// handles downward-facing surfaces with the same two intersections.
const LAYER_PRELUDE: &str = r#"
const LAYER_STEPS: i32 = 12;
const LAYER_SHADOW_STEPS: i32 = 6;
const UP: vec3<f32> = vec3<f32>(0.0, 0.0, 1.0);
const TOP_ROAD_DIR: vec3<f32> = vec3<f32>(0.70710678, 0.70710678, 0.0);

fn bead_filter(footprint: f32) -> f32 {
    if (footprint >= 1.0) {
        return 0.0;
    }
    let x = PI * footprint;
    if (x < 1e-4) {
        return 1.0;
    }
    return sin(x) / x;
}

fn bead_depth(u: f32) -> f32 {
    let q = 2.0 * fract(u) - 1.0;
    return (q * q) * (q * q);
}

fn bead_section(u: f32, footprint: f32) -> vec2<f32> {
    let width = max(footprint, 0.002);
    let ends = vec2<f32>(fract(u)) + vec2<f32>(-0.5, 0.5) * width;
    let cell = floor(ends);
    let q = 2.0 * (ends - cell) - 1.0;
    let depth = (q * q) * (q * q);
    let integral = 0.1 * q * depth + 0.2 * cell;
    return vec2<f32>(integral.y - integral.x, depth.y - depth.x) / width;
}

fn flow_hash(cell: f32) -> f32 {
    let h = fract(cell * 0.1031);
    return fract(h * (h + 33.33) * (h + h)) - 0.5;
}

fn wall_flow(layers: f32, footprint: f32) -> f32 {
    let band = layers * 0.25;
    let cell = floor(band);
    return mix(flow_hash(cell), flow_hash(cell + 1.0), smoothstep(0.0, 1.0, fract(band)))
         * (1.0 - smoothstep(1.0, 4.0, footprint));
}

fn feed_drift(p: vec3<f32>) -> f32 {
    let u = dot(p, vec3<f32>(0.17, 0.11, 0.73));
    return mix(flow_hash(floor(u)), flow_hash(floor(u) + 1.0), smoothstep(0.0, 1.0, fract(u)));
}

struct Terrace {
    pos: vec3<f32>,
    normal: vec3<f32>,
    lip: vec3<f32>,
    visibility: f32,
    contact: f32,
}

fn terrace_hit(p: vec3<f32>, n: vec3<f32>, view: vec3<f32>, key: vec3<f32>, footprint: f32) -> Terrace {
    var hit = Terrace(p, n, vec3<f32>(0.0, 0.0, 1e4), 1.0, 1.0);
    let k = length(n.xy);
    let facing = smoothstep(0.025, 0.12, abs(n.z)) * smoothstep(0.008, 0.04, k);
    let weight = facing * smoothstep(0.01, 0.08, dot(n, view)) * (1.0 - smoothstep(0.20, 0.65, footprint));
    if (weight <= 0.0) { return hit; }
    let outward = n.xy / k;
    let up = sign(n.z);
    let u = fract(p.z * up / LAYER_HEIGHT);
    let run = LAYER_HEIGHT * abs(n.z) / k;
    let lateral = dot(outward, view.xy);
    var riser = 1e6;
    var tread = 1e6;
    if (lateral > 0.0) { riser = (1.0 - u) * run / lateral; }
    if (up * view.z > 0.0) { tread = u * LAYER_HEIGHT / (up * view.z); }
    let travel = min(tread, riser);
    hit.pos = p - view * travel * weight;
    let setback = clamp(travel * dot(n, view) / k, 0.0, run);
    let height = clamp(LAYER_HEIGHT * u - travel * up * view.z, 0.0, LAYER_HEIGHT);
    let shoulder = min(0.037, 0.35 * run);
    var vertical = 0.5 * (1.0 - smoothstep(0.0, shoulder, LAYER_HEIGHT - height));
    var root_dist = height;
    if (tread <= riser) {
        vertical = 0.5 + 0.5 * smoothstep(0.0, shoulder, setback);
        root_dist = run - setback;
        let cast_length = LAYER_HEIGHT * max(-dot(outward, key.xy), 0.0) / max(up * key.z, 0.05);
        if (cast_length > 0.0) {
            hit.visibility = mix(1.0, 0.25 + 0.75 * smoothstep(0.65 * cast_length, 1.35 * cast_length, root_dist), weight);
        }
        hit.lip = vec3<f32>(-outward, setback);
    }
    let face = normalize(vec3<f32>(outward * (1.0 - vertical), up * vertical));
    hit.normal = normalize(mix(n, face, weight));
    hit.contact = 1.0 - 0.24 * weight * exp2(-root_dist / max(shoulder, 0.002));
    return hit;
}

fn lattice_hash(seed: vec4<u32>) -> vec4<f32> {
    let a = (seed ^ (seed >> vec4<u32>(16u))) * 0x7feb352du;
    let b = (a ^ (a >> vec4<u32>(15u))) * 0x846ca68bu;
    return vec4<f32>(b >> vec4<u32>(8u)) * (1.0 / 16777216.0);
}

fn polymer_grain(p: vec3<f32>) -> vec3<f32> {
    let cell = bitcast<vec3<u32>>(vec3<i32>(floor(p)));
    let t = smoothstep(vec3<f32>(0.0), vec3<f32>(1.0), fract(p));
    let corners = vec4<u32>(0u, 1u, 65537u, 65538u);
    let seed = cell.x + cell.y * 65537u + cell.z * 0x9e3779b9u + corners;
    let lo = lattice_hash(seed);
    let hi = lattice_hash(seed + 0x9e3779b9u);
    let h = mix(lo, hi, t.z);
    let dz = hi - lo;
    let f = fract(p);
    return 6.0 * f * (1.0 - f) * vec3<f32>(
        mix(h.y - h.x, h.w - h.z, t.y),
        mix(h.z - h.x, h.w - h.y, t.x),
        mix(mix(dz.x, dz.y, t.x), mix(dz.z, dz.w, t.x), t.y));
}

fn skin_bead(u: f32, footprint: f32, relief: f32, drift: f32, ray: f32) -> vec4<f32> {
    let atten = bead_filter(2.0 * footprint);
    if (footprint >= 1.0) { return vec4<f32>(0.0); }
    var phase = u + 0.065 * drift;
    let travel = relief * ray * atten;
    if (abs(travel) > footprint * 0.25) {
        var near = 0.0;
        var far = 1.0;
        for (var i = 0; i < 6; i++) {
            let mid = (near + far) * 0.5;
            if (mid < bead_depth(phase - travel * mid)) { near = mid; } else { far = mid; }
        }
        phase -= travel * (near + far) * 0.5;
    }
    let flow = flow_hash(floor(phase)) * atten;
    let section = bead_section(phase, footprint);
    let tint = 0.50 * (0.2 - section.x) * (1.0 - smoothstep(0.35, 1.0, footprint));
    let drag = phase * 6.0 + drift * 0.18;
    let streak = (flow_hash(floor(drag) + 1.0) - flow_hash(floor(drag)))
               * (6.0 * fract(drag) * (1.0 - fract(drag))) * bead_filter(footprint * 6.0);
    let slope = section.y * (1.0 + 0.32 * flow) + 1.65 * streak;
    return vec4<f32>(slope * relief * atten, tint, atten * atten, flow);
}

fn layer_slope_amplitude(facing: f32) -> f32 {
    return 8.0 * LAYER_RELIEF * facing / LAYER_HEIGHT;
}

fn layer_roughness(base: f32, facing: f32, atten: f32) -> f32 {
    let amplitude = layer_slope_amplitude(facing);
    let lost_variance = amplitude * amplitude * (1.0 - atten * atten) / 7.0;
    let alpha = base * base;
    return sqrt(sqrt(alpha * alpha + 2.0 * lost_variance));
}

fn layer_facing(n: vec3<f32>) -> f32 {
    let facing = 1.0 - abs(n.z);
    return select(smoothstep(LAYER_FACING_FADE, 1.0, facing), 0.0, facing < LAYER_FACING_FADE);
}

fn layer_depth(z: f32, facing: f32, atten: f32) -> f32 {
    return LAYER_RELIEF * facing * mix(0.2, bead_depth(z / LAYER_HEIGHT), atten);
}

fn layer_march(wpos: vec3<f32>, n: vec3<f32>, v: vec3<f32>, facing: f32, atten: f32) -> vec3<f32> {
    let march = -v / max(dot(n, v), 0.08);
    if (atten == 0.0) {
        return wpos + march * (LAYER_RELIEF * facing * 0.2);
    }
    let dt = LAYER_RELIEF / f32(LAYER_STEPS);
    var prev_t = 0.0;
    var prev_h = layer_depth(wpos.z, facing, atten);
    var t = 0.0;
    for (var i = 0; i < LAYER_STEPS; i = i + 1) {
        t = t + dt;
        let h = layer_depth((wpos + march * t).z, facing, atten);
        if (h <= t) {
            let before = prev_h - prev_t;
            let after = h - t;
            t = mix(prev_t, t, before / max(before - after, 1e-6));
            break;
        }
        prev_t = t;
        prev_h = h;
    }
    return wpos + march * t;
}

fn bead_normal(n: vec3<f32>, across: vec3<f32>, slope: f32) -> vec3<f32> {
    let along = across - n * dot(n, across);
    return normalize(n + along * slope);
}

fn layer_self_shadow(hit: vec3<f32>, n: vec3<f32>, l: vec3<f32>, facing: f32, atten: f32) -> f32 {
    let nl = dot(n, l);
    if (nl <= 0.0 || nl >= abs(l.z) * layer_slope_amplitude(facing) * atten) {
        return 1.0;
    }
    let march = l / max(nl, 0.08);
    let here = layer_depth(hit.z, facing, atten);
    var blocked = 0.0;
    for (var i = 1; i <= LAYER_SHADOW_STEPS; i = i + 1) {
        let t = LAYER_RELIEF * f32(i) / f32(LAYER_SHADOW_STEPS);
        let h = layer_depth((hit + march * t).z, facing, atten);
        blocked = max(blocked, (here - t) - h);
    }
    return 1.0 - clamp(blocked / LAYER_RELIEF, 0.0, 1.0) * LAYER_SELF_SHADOW;
}
"#;

// The PCF kernel pairs adjacent box-filter weights into one bilinear compare.
// At each end the weight includes the subtexel fraction of the kernel centre.
const SCENE_BINDINGS: &str = r#"
struct Scene {
    view_proj: mat4x4<f32>,
    light_vp: mat4x4<f32>,
    eye_time: vec4<f32>,
    fill_lines: vec4<f32>,
    key_ldr: vec4<f32>,
    viewport: vec4<f32>,
    shadow: vec4<f32>,
    floor_plane: vec4<f32>,
    toggles: vec4<f32>,
}

@group(0) @binding(0) var<uniform> scene: Scene;
@group(0) @binding(1) var t_shadow: texture_depth_2d;
@group(0) @binding(2) var s_shadow: sampler_comparison;
@group(0) @binding(3) var t_screen: texture_2d<f32>;
@group(0) @binding(4) var s_screen: sampler;
@group(0) @binding(5) var t_contours: texture_2d<u32>;
@group(0) @binding(6) var t_underside: texture_depth_2d;
@group(0) @binding(7) var t_rays: texture_2d<u32>;
@group(0) @binding(8) var t_studio: texture_2d<f32>;
@group(0) @binding(9) var t_table: texture_2d<f32>;
@group(0) @binding(10) var s_photo: sampler;

fn env_radiance(world: vec3<f32>, roughness: f32) -> vec3<f32> {
    let r = studio_frame(world);
    let lod = 5.0 * roughness;
    let margin = exp2(ceil(lod)) / 256.0;
    let u = 0.5 + atan2(r.y, r.x + 1e-8) / (2.0 * PI);
    let v = clamp(acos(clamp(r.z, -1.0, 1.0)) / PI, margin, 1.0 - margin);
    return textureSampleLevel(t_studio, s_photo, vec2<f32>(u, v), lod).rgb;
}

fn word_coord(i: u32, width: u32) -> vec2<u32> {
    if ((width & (width - 1u)) != 0u) {
        return vec2<u32>(i % width, i / width);
    }
    return vec2<u32>(i & (width - 1u), i >> firstTrailingBit(width));
}

fn contour_word(i: u32, width: u32) -> vec4<u32> {
    return textureLoad(t_contours, word_coord(i, width), 0);
}

fn closest_lip(p: vec3<f32>) -> vec3<f32> {
    let reach = 3.25 * TOP_ROAD_SPACING;
    var best = reach * reach;
    var across = TOP_ROAD_DIR.xy;
    let width = textureDimensions(t_contours).x;
    let end = contour_word(1u, width).z;
    var i = 0u;
    while (i < end) {
        let header = contour_word(i + 1u, width);
        let z = bitcast<vec2<f32>>(header.xy);
        if (p.z < z.x - 0.002 || p.z > z.y + 0.002) { i = header.z; continue; }
        let xy = bitcast<vec4<f32>>(contour_word(i, width));
        if (header.w == 0u) {
            let delta = max(max(xy.xy - p.xy, p.xy - xy.zw), vec2<f32>(0.0));
            if (dot(delta, delta) >= best) { i = header.z; continue; }
        } else {
            let edge = xy.zw - xy.xy;
            let v = p.xy - xy.xy;
            let delta = v - edge * clamp(dot(v, edge) / dot(edge, edge), 0.0, 1.0);
            let d2 = dot(delta, delta);
            if (d2 < best) {
                best = d2;
                across = delta * inverseSqrt(max(d2, 1e-12));
            }
        }
        i += 2u;
    }
    return vec3<f32>(across, sqrt(best));
}

fn screen_uv(frag: vec2<f32>) -> vec2<f32> {
    return (frag - scene.viewport.xy) / max(scene.viewport.zw, vec2<f32>(1.0));
}

fn scene_out(linear_colour: vec3<f32>) -> vec4<f32> {
    return vec4<f32>(scene_rgb(linear_colour, scene.key_ldr.w), 1.0);
}

fn backdrop_linear(uv: vec2<f32>) -> vec3<f32> {
    let from_bottom = vec2<f32>(uv.x, 1.0 - uv.y);
    var d = from_bottom - BACKDROP_FOCUS;
    d.x = d.x * max(scene.viewport.z, 1.0) / max(scene.viewport.w, 1.0);
    let sweep = 1.0 - smoothstep(0.04, 0.92, length(d));
    return mix(BACKDROP_EDGE, BACKDROP_CENTRE, sweep * sweep);
}

fn shadow_factor(wpos: vec3<f32>, n: vec3<f32>) -> f32 {
    if (scene.shadow.x < 0.5) {
        return 1.0;
    }
    let key_dir = scene.key_ldr.xyz;
    let slope = clamp(1.0 - dot(n, key_dir), 0.0, 1.0);
    let normal_offset = scene.shadow.z
                      * (SHADOW_NORMAL_OFFSET_TEXELS + slope * SHADOW_SLOPE_OFFSET);
    let clip = scene.light_vp * vec4<f32>(wpos + n * normal_offset, 1.0);
    let ndc = clip.xyz / clip.w;
    let coord = vec3<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5, ndc.z);
    if (coord.x < 0.0 || coord.x > 1.0 || coord.y < 0.0 || coord.y > 1.0
     || coord.z < 0.0 || coord.z > 1.0) {
        return 1.0;
    }
    let radius = scene.shadow.w;
    let texel = scene.shadow.y;
    let reference = coord.z - texel * (0.3 + 0.5 * slope);
    if (radius > 1.5) {
        let right = normalize(cross(UP, key_dir));
        let up = cross(key_dir, right);
        let gradient = vec2<f32>(dot(n, right), -dot(n, up))
                     / (SHADOW_DEPTH_TO_WIDTH * max(dot(n, key_dir), 0.18));
        let angle = 2.399963 * scene.shadow.x + dot(wpos, vec3<f32>(0.31, 0.24, 0.13));
        let spin = vec2<f32>(cos(angle), sin(angle));
        let rotate = mat2x2<f32>(spin, vec2<f32>(-spin.y, spin.x));
        let scale = SOFTBOX_TAN_RADIUS * SHADOW_DEPTH_TO_WIDTH;
        let search = min(0.10, max(2.0 * texel, scale * coord.z));
        let dims = vec2<i32>(textureDimensions(t_shadow));
        var separation = 0.0;
        var blockers = 0.0;
        for (var i = 0u; i < 24u; i += 2u) {
            let offset = rotate * SOFTBOX_DISK[i] * search;
            let ij = clamp(vec2<i32>((coord.xy + offset) * vec2<f32>(dims)), vec2<i32>(0), dims - 1);
            let sampled_offset = (vec2<f32>(ij) + 0.5) * texel - coord.xy;
            let gap = reference + dot(gradient, sampled_offset) - textureLoad(t_shadow, ij, 0);
            if (gap > texel) { separation += gap; blockers += 1.0; }
        }
        if (blockers > 0.0) {
            let penumbra = min(search, scale * separation / blockers);
            if (penumbra > 1.5 * texel) {
                var visible = 0.0;
                for (var i = 0u; i < 24u; i++) {
                    let offset = rotate * SOFTBOX_DISK[i] * penumbra;
                    visible += textureSampleCompareLevel(t_shadow, s_shadow, coord.xy + offset,
                        reference + dot(gradient, offset));
                }
                return mix(1.0, visible / 24.0, CONTACT_SHADOW_STRENGTH);
            }
        }
    }
    let grid = coord.xy / texel - 0.5;
    let f = fract(grid);
    let first = 2.0 - f;
    let last = 1.0 + f;
    let origin = floor(grid) + 0.5;
    var offsets = array<vec2<f32>, 3>(origin - radius + 1.0 / first,
        origin + 0.5, origin + radius + f / last);
    var weights = array<vec2<f32>, 3>(first, vec2<f32>(2.0), last);
    let pairs = i32(radius) + 1;
    if (pairs == 2) {
        offsets[1] = offsets[2];
        weights[1] = last;
    }
    var sum = 0.0;
    for (var y = 0; y < pairs; y++) {
        for (var x = 0; x < pairs; x++) {
            sum += weights[x].x * weights[y].y * textureSampleCompareLevel(
                t_shadow,
                s_shadow,
                vec2<f32>(offsets[x].x, offsets[y].y) * texel,
                reference
            );
        }
    }
    let width = 2.0 * radius + 1.0;
    return mix(1.0, sum / (width * width), CONTACT_SHADOW_STRENGTH);
}
"#;

// During orbit, approximate wall thickness from the key depth map. Once
// stationary, follow each light sample through the shell and test the exit
// point for occlusion by other walls.
// The underside map stores clearance in UV units; concentrate taps near the
// receiver and rotate the disk across accumulation samples.
const SCENE_ENTRY_POINTS: &str = r#"
fn studio_position(p: vec3<f32>) -> vec3<f32> {
    return (p - scene.floor_plane.xyz) * (FLOOR_RADIUS_MULTIPLE / max(scene.floor_plane.w, 1e-3));
}

fn key_falloff(p: vec3<f32>) -> f32 {
    let delta = p - scene.key_ldr.xyz * 4.0;
    return 16.0 / max(dot(delta, delta), 8.0);
}

fn optical_path(p: vec3<f32>, dir: vec3<f32>, trace: bool) -> f32 {
    if (trace) {
        let distance = 0.012 + trace_mesh(p + dir * 0.012, dir, false).distance;
        if (distance > 8.0) { return 0.0; }
        let outside = p + dir * (distance + 0.012);
        return select(distance, 0.0, trace_mesh(outside, dir, true).distance < 1e19);
    }
    let light = scene.light_vp * vec4<f32>(p, 1.0);
    let uv = light.xy * vec2<f32>(0.5, -0.5) + 0.5;
    let dims = vec2<i32>(textureDimensions(t_shadow));
    let ij = vec2<i32>(uv * vec2<f32>(dims));
    let depth = textureLoad(t_shadow, ij, 0);
    return (light.z - depth) * SHADOW_DEPTH_TO_WIDTH * scene.shadow.z / scene.shadow.y;
}

fn transmitted_key(p: vec3<f32>, normal: vec3<f32>, pigment: vec3<f32>, dir: vec3<f32>, trace: bool) -> vec3<f32> {
    let back = -dot(normal, dir);
    if (back <= 0.0 || scene.shadow.x < 0.5) { return vec3<f32>(0.0); }
    let path_mm = optical_path(p, dir, trace);
    if (path_mm <= 0.0 || path_mm > 8.0) { return vec3<f32>(0.0); }
    let extinction = vec3<f32>(2.8) - 1.65 * clamp(pigment, vec3<f32>(0.0), vec3<f32>(1.0));
    return pigment * exp2(-path_mm * extinction) * (0.48 * back / PI);
}

fn floor_visibility(p: vec2<f32>) -> f32 {
    if (scene.shadow.x < 0.5 || dot(p, p) > 1.96) { return 1.0; }
    let uv = p * 0.5 + 0.5;
    let dims = vec2<f32>(textureDimensions(t_underside));
    let angle = 2.399963 * scene.shadow.x + dot(p, vec2<f32>(11.0, 17.0));
    let spin = vec2<f32>(cos(angle), sin(angle));
    let rotate = mat2x2<f32>(spin, vec2<f32>(-spin.y, spin.x));
    var blocked = 0.0;
    for (var i = 0u; i < 24u; i++) {
        let disk = SOFTBOX_DISK[i];
        let offset = rotate * disk * (0.19 * dot(disk, disk));
        let at = uv + offset;
        if (any(at < vec2<f32>(0.0)) || any(at >= vec2<f32>(1.0))) { continue; }
        let gap = textureLoad(t_underside, vec2<i32>(at * dims), 0);
        let r2 = dot(offset, offset);
        if (gap < 1.0) { blocked += r2 / (r2 + gap * gap); }
    }
    return 1.0 - 0.94 * blocked / 24.0;
}

struct RayHit {
    distance: f32,
    normal: vec3<f32>,
    colour: vec3<f32>,
}

fn ray_word(index: u32, width: u32) -> vec4<u32> {
    return textureLoad(t_rays, word_coord(index, width), 0);
}

fn trace_mesh(origin: vec3<f32>, dir: vec3<f32>, any_hit: bool) -> RayHit {
    let width = textureDimensions(t_rays).x;
    let root = ray_word(0u, width);
    let inv = select(vec3<f32>(-1.0), vec3<f32>(1.0), dir >= vec3<f32>(0.0)) / max(abs(dir), vec3<f32>(1e-8));
    var hit = RayHit(1e20, vec3<f32>(0.0), vec3<f32>(0.0));
    var i = 0u;
    var lower = root;
    loop {
        let upper = ray_word(i + 1u, width);
        let a = (bitcast<vec3<f32>>(lower.xyz) - origin) * inv;
        let b = (bitcast<vec3<f32>>(upper.xyz) - origin) * inv;
        let near = min(a, b);
        let far = max(a, b);
        let intersects = max(max(near.x, near.y), max(near.z, 0.0)) <= min(min(far.x, far.y), min(far.z, hit.distance));
        let count = select(0u, upper.w, intersects);
        i = select(lower.w, i + 2u, intersects);
        for (var j = 0u; j < count; j++) {
            let vertex = bitcast<vec4<f32>>(ray_word(i, width));
            let ab = bitcast<vec4<f32>>(ray_word(i + 1u, width));
            let ac = bitcast<vec4<f32>>(ray_word(i + 2u, width));
            i += 3u;
            let h = cross(dir, ac.xyz);
            let det = dot(ab.xyz, h);
            if (abs(det) < 1e-9) { continue; }
            let s = origin - vertex.xyz;
            let u = dot(s, h) / det;
            if (u < 0.0 || u > 1.0) { continue; }
            let q = cross(s, ab.xyz);
            let v = dot(dir, q) / det;
            if (v < 0.0 || u + v > 1.0) { continue; }
            let t = dot(ac.xyz, q) / det;
            if (t <= 0.001 || t >= hit.distance) { continue; }
            hit.distance = t;
            if (any_hit) { return hit; }
            hit.normal = normalize(cross(ab.xyz, ac.xyz)) * sign(det);
            hit.colour = vec3<f32>(vertex.w, ab.w, ac.w);
        }
        if (i >= root.w) { break; }
        lower = ray_word(i, width);
    }
    return hit;
}

fn scatter(axis: vec3<f32>, disk: vec2<f32>) -> vec3<f32> {
    let pole = select(UP, vec3<f32>(1.0, 0.0, 0.0), abs(axis.z) > 0.99);
    let tangent = normalize(cross(axis, pole));
    return normalize(axis + tangent * disk.x + cross(axis, tangent) * disk.y);
}

fn bounce_radiance(origin: vec3<f32>, ray: vec3<f32>, studio: vec3<f32>) -> vec3<f32> {
    let hit = trace_mesh(origin, ray, false);
    if (hit.distance > 1e19) { return studio; }
    let point = origin + ray * hit.distance;
    let n = hit.normal;
    let key = max(dot(n, scene.key_ldr.xyz), 0.0);
    var irradiance = env_irradiance(n) + FILL_COLOUR * max(dot(n, scene.fill_lines.xyz), 0.0) / PI;
    if (key > 0.0) {
        let light = scene.light_vp * vec4<f32>(point + n * scene.shadow.z, 1.0);
        let uv = light.xy * vec2<f32>(0.5, -0.5) + 0.5;
        let visible = textureSampleCompareLevel(t_shadow, s_shadow, uv, light.z - scene.shadow.y);
        irradiance += KEY_COLOUR * (key * visible * key_falloff(studio_position(point)) / PI);
    }
    return hit.colour * irradiance;
}

fn light_disk(pixel: vec2<f32>) -> vec2<f32> {
    let sample_id = u32(scene.shadow.x) - 2u;
    let index = (sample_id * 17u) % 24u;
    let noise = fract(52.9829189 * fract(dot(pixel, vec2<f32>(0.06711056, 0.00583715))));
    let spin = (2.0 * noise + f32(sample_id / 24u)) * PI;
    let rot = vec2<f32>(cos(spin), sin(spin));
    return mat2x2<f32>(rot, vec2<f32>(-rot.y, rot.x)) * SOFTBOX_DISK[index];
}

fn unblocked(origin: vec3<f32>, n: vec3<f32>, dir: vec3<f32>) -> f32 {
    if (dot(n, dir) <= 0.0) { return 0.0; }
    return select(1.0, 0.0, trace_mesh(origin, dir, true).distance < 1e19);
}

struct MeshIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
    @location(3) bad: f32,
}

struct MeshOut {
    @builtin(position) @invariant clip: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) wpos: vec3<f32>,
    @location(2) color: vec3<f32>,
    @location(3) bad: f32,
}

@vertex
fn vs_mesh(v: MeshIn) -> MeshOut {
    var out: MeshOut;
    out.clip = scene.view_proj * vec4<f32>(v.pos, 1.0);
    out.normal = v.normal;
    out.wpos = v.pos;
    out.color = v.color;
    out.bad = v.bad;
    return out;
}

@fragment
fn fs_depth_normal(v: MeshOut) -> @location(0) vec4<f32> {
    return vec4<f32>(normalize(v.normal) * 0.5 + 0.5, 1.0);
}

@fragment
fn fs_mesh(v: MeshOut) -> @location(0) vec4<f32> {
    let trace = TRACING;
    let sample_width = select(1.0, 0.5, trace);
    let wall_footprint = fwidth(v.wpos.z / LAYER_HEIGHT) * sample_width;
    let layers = v.wpos.z / LAYER_HEIGHT;
    let dx = dpdx(v.wpos.xy) * (sample_width / TOP_ROAD_SPACING);
    let dy = dpdy(v.wpos.xy) * (sample_width / TOP_ROAD_SPACING);
    let pixel_mm = max(max(length(dx), length(dy)) * TOP_ROAD_SPACING, wall_footprint * LAYER_HEIGHT);
    let eye = scene.eye_time.xyz;
    let key_dir = scene.key_ldr.xyz;
    var n = normalize(v.normal);
    let view = normalize(eye - v.wpos);
    if (dot(n, view) < 0.0) {
        n = -n;
    }
    var nv = max(dot(n, view), 1e-4);

    var gi = vec4<f32>(0.0, 0.0, 0.0, 1.0);
    if (scene.toggles.x > 0.5) {
        gi = textureSampleLevel(t_screen, s_screen, screen_uv(v.clip.xy), 0.0);
    }
    let ao = mix(1.0, gi.a, OCCLUSION_STRENGTH);

    if (v.bad > 1.5) {
        let base = decode_srgb(v.color);
        let high = max(base.r, max(base.g, base.b));
        let low = min(base.r, min(base.g, base.b));
        let opposed = vec3<f32>(high + low) - base;
        let venom = mix(vec3<f32>(0.85, 0.16, 0.02), opposed, smoothstep(0.04, 0.22, high - low));
        let ember = normalize(venom + vec3<f32>(1e-4));
        let rim = pow(1.0 - nv, 2.0);
        let pulse = 0.55 + 0.45 * sin(scene.eye_time.w * 1.7);
        let key = max(dot(n, key_dir), 0.0);
        let cut = ember * (0.10 + 0.22 * key) * ao
                + ember * (0.30 + 0.45 * pulse) * (0.40 + rim);
        return scene_out(cut);
    }

    if (v.bad > 0.5) {
        let rim = pow(1.0 - nv, 2.5);
        let pulse = 0.70 + 0.30 * sin(scene.eye_time.w * 3.2);
        let key = max(dot(n, key_dir), 0.0);
        let flagged = vec3<f32>(0.32, 0.015, 0.02) * (0.35 + 0.9 * key) * ao
                    + vec3<f32>(2.60, 0.30, 0.14) * rim * pulse;
        return scene_out(flagged);
    }

    let surface_normal = n;
    var grooves = 1.0;
    var tint = 0.0;
    var roughness = MATERIAL_ROUGHNESS;
    var grain = vec3<f32>(0.0);
    var base_roughness = MATERIAL_ROUGHNESS;
    var contact = 1.0;
    if (scene.fill_lines.w > 0.5) {
        var hit = Terrace(v.wpos, n, vec3<f32>(0.0, 0.0, 1e4), 1.0, 1.0);
        if (scene.toggles.z > 0.5) {
            hit = terrace_hit(v.wpos, n, view, key_dir, wall_footprint);
            n = hit.normal;
            grooves = hit.visibility;
            contact = hit.contact;
        }
        let drift = feed_drift(hit.pos);
        let polish = 1.0 - smoothstep(0.018, 0.075, pixel_mm);
        base_roughness = 0.39 + 0.035 * drift;
        roughness = base_roughness;
        let lines = layer_facing(n);
        if (lines > 0.0) {
            let feed = wall_flow(layers * 0.23, wall_footprint * 0.23);
            let pulse = flow_hash(floor(layers)) * bead_filter(wall_footprint);
            let flow = lines * (0.55 * wall_flow(layers, wall_footprint) + 0.22 * feed + 0.65 * pulse);
            base_roughness += 0.14 * flow;
            roughness = base_roughness;
            grain = UP;
            let atten = bead_filter(wall_footprint * LAYER_SHADING_HARMONICS);
            if (wall_footprint < 1.0) {
                let bead_pos = hit.pos + UP * (0.018 * drift + 0.012 * feed);
                let wpos = layer_march(bead_pos, n, view, lines, atten);
                grooves *= layer_self_shadow(wpos, n, key_dir, lines, atten);
                let section = bead_section(wpos.z / LAYER_HEIGHT, wall_footprint);
                n = bead_normal(n, UP, section.y * (LAYER_RELIEF / LAYER_HEIGHT) * lines * atten * (1.0 + 0.24 * flow));
                tint = 0.55 * (0.2 - section.x) * lines * (1.0 - smoothstep(0.35, 1.0, wall_footprint));
            }
            roughness = min(1.0, layer_roughness(roughness, lines, atten));
            tint += 0.095 * flow;
        }

        let top = smoothstep(0.92, 0.99, hit.normal.z);
        if (top > 0.0) {
            let even_layer = fract(round(hit.pos.z / LAYER_HEIGHT) * 0.5) < 0.5;
            let road_dir = vec3<f32>(TOP_ROAD_DIR.x, select(-TOP_ROAD_DIR.y, TOP_ROAD_DIR.y,
                even_layer), 0.0);
            let road = dot(hit.pos, road_dir) / TOP_ROAD_SPACING;
            let relief = (TOP_ROAD_RELIEF / TOP_ROAD_SPACING) * top;
            var lip = hit.lip;
            if (lip.z > 1000.0 && scene.toggles.y > 0.5) { lip = closest_lip(v.wpos); }
            let turns = lip.z / TOP_ROAD_SPACING;
            let perimeter = 1.0 - smoothstep(2.85, 3.15, turns);
            var fill = vec4<f32>(0.0);
            var rim = vec4<f32>(0.0);
            let ray = view.xy / max(view.z, 0.12);
            if (perimeter < 1.0) {
                fill = skin_bead(road, abs(dot(dx, road_dir.xy)) + abs(dot(dy, road_dir.xy)), relief, drift, dot(ray, road_dir.xy));
            }
            if (perimeter > 0.0) {
                rim = skin_bead(turns, abs(dot(dx, lip.xy)) + abs(dot(dy, lip.xy)), relief, drift, dot(ray, lip.xy));
            }
            let bead = mix(fill, rim, perimeter);
            let slope = mix(road_dir * fill.x, vec3<f32>(lip.xy * rim.x, 0.0), perimeter);
            n = normalize(n + slope - n * dot(slope, n));
            if (hit.lip.z > 1000.0 && perimeter > 0.0) {
                let shoulder = 0.48 * LAYER_HEIGHT;
                let d = clamp(1.0 - lip.z / shoulder, 0.0, 1.0);
                let roll = d * d * top * min(1.0, shoulder / max(pixel_mm, 0.001));
                n = normalize(n - vec3<f32>(lip.xy, 0.0) * (1.3 * roll));
            }
            grain = select(road_dir, vec3<f32>(lip.xy, 0.0), perimeter > 0.5);
            tint += top * (bead.y + 0.045 * bead.w);
            base_roughness += top * 0.13 * bead.w;
            roughness = sqrt(sqrt(pow(base_roughness, 4.0) + (128.0 / 7.0) * relief * relief * (1.0 - bead.z)));
        }
        if (polish > 0.0) {
            let bump = polymer_grain(hit.pos / 0.075);
            n = normalize(n + 0.075 * polish * (bump - n * dot(n, bump)));
        }
        grain -= n * dot(n, grain);
        grain *= inverseSqrt(max(dot(grain, grain), 1e-6));
        nv = max(dot(n, view), 1e-4);
    }

    let albedo = decode_srgb(v.color) * (1.0 + tint);
    let f0 = vec3<f32>(MATERIAL_F0);
    let p = studio_position(v.wpos);
    let origin = v.wpos + surface_normal * 0.012;
    var disk = vec2<f32>(0.0);
    var key_sample = key_dir;
    var fill_sample = scene.fill_lines.xyz;
    var fill_visibility = ao;
    var key_visibility = 1.0;
    if (trace) {
        disk = light_disk(v.clip.xy);
        key_sample = scatter(key_dir, disk * SOFTBOX_TAN_RADIUS);
        fill_sample = scatter(scene.fill_lines.xyz, disk * 0.19);
        key_visibility = unblocked(origin, n, key_sample);
        fill_visibility = unblocked(origin, n, fill_sample);
    } else {
        key_visibility = shadow_factor(v.wpos, surface_normal);
    }
    let shadow = key_visibility * grooves;
    let key = direct_lobe(n, view, key_sample, albedo, f0, base_roughness, grain, roughness) * shadow;
    let through = transmitted_key(v.wpos, surface_normal, albedo, key_sample, trace);
    var lit = (key + through) * KEY_COLOUR * key_falloff(p);
    roughness = sqrt(base_roughness * roughness);
    let fill_width = select(sqrt(roughness * roughness + 0.14), roughness, trace);
    lit += direct_lobe(n, view, fill_sample, albedo, f0, fill_width, grain, fill_width)
         * FILL_COLOUR * fill_visibility;
    var indirect = env_irradiance(n);
    if (scene.toggles.x > 0.5) {
        indirect *= gi.rgb / max(env_irradiance(surface_normal), vec3<f32>(0.025));
    }
    if (trace) {
        let tangent_disk = vec2<f32>(disk.y, -disk.x);
        let cosine = sqrt(max(1.0 - dot(disk, disk), 1e-5));
        let diffuse_ray = scatter(surface_normal, tangent_disk / cosine);
        let sky = env_radiance(diffuse_ray, 0.5);
        let bounce = bounce_radiance(origin, diffuse_ray, sky);
        let corrected = env_irradiance(n) + bounce - sky;
        indirect = mix(indirect, corrected, 0.65);
    }
    lit += (1.0 - MATERIAL_F0) * albedo * indirect * contact;
    let reflected = reflect(-view, n);
    var studio = env_radiance(reflected, roughness);
    if (trace) {
        let ray = scatter(reflected, disk * (1.8 * roughness * roughness));
        if (dot(ray, surface_normal) > 0.0) {
            studio = bounce_radiance(origin, ray, studio);
        }
    }
    lit = lit + ibl_specular(studio, f0, roughness, nv, ao * contact);

    return scene_out(lit);
}

struct FullscreenOut {
    @builtin(position) clip: vec4<f32>,
}

@vertex
fn vs_backdrop(@builtin(vertex_index) index: u32) -> FullscreenOut {
    var out: FullscreenOut;
    let p = vec2<f32>(f32((index << 1u) & 2u), f32(index & 2u));
    out.clip = vec4<f32>(p * 2.0 - 1.0, 1.0, 1.0);
    return out;
}

@fragment
fn fs_backdrop(v: FullscreenOut) -> @location(0) vec4<f32> {
    return scene_out(backdrop_linear(screen_uv(v.clip.xy)));
}

struct FloorOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) wpos: vec3<f32>,
}

@vertex
fn vs_floor(@builtin(vertex_index) index: u32) -> FloorOut {
    var out: FloorOut;
    let corner = vec2<f32>(f32(index & 1u), f32((index >> 1u) & 1u)) * 2.0 - 1.0;
    let world = scene.floor_plane.xyz + vec3<f32>(corner * scene.floor_plane.w, 0.0);
    out.wpos = world;
    out.clip = scene.view_proj * vec4<f32>(world, 1.0);
    return out;
}

@fragment
fn fs_floor(v: FloorOut) -> @location(0) vec4<f32> {
    let uv = screen_uv(v.clip.xy);
    let backdrop = backdrop_linear(uv);
    let p = studio_position(v.wpos);
    let radial = length(p.xy) / FLOOR_RADIUS_MULTIPLE;
    let grain_axis = vec2<f32>(0.928477, 0.371391);
    let across = vec2<f32>(-grain_axis.y, grain_axis.x);
    let st = vec2<f32>(dot(v.wpos.xy, across), dot(v.wpos.xy, grain_axis)) / 375.0 + 0.5;
    let footprint = max(length(dpdx(st)), length(dpdy(st))) * 1024.0;
    let presence = (1.0 - smoothstep(FLOOR_FADE_FRACTION, 1.0, radial)) * scene.toggles.y;
    if (presence <= 0.0) {
        return scene_out(backdrop);
    }

    let visibility = floor_visibility(p.xy);
    let lod = log2(max(footprint, 1.0));
    let wood = textureSampleLevel(t_table, s_photo, st, lod);
    let varnish = sqrt(wood.a * wood.a + 0.085);
    let delta = vec2<f32>(1.0 / 1024.0, 0.0);
    let pores = textureSampleLevel(t_table, s_photo, st + delta, lod).a
              - textureSampleLevel(t_table, s_photo, st - delta, lod).a;
    let n = normalize(UP + vec3<f32>(across * (0.2 * pores), 0.0));
    let view = normalize(scene.eye_time.xyz - v.wpos);
    let nv = max(dot(n, view), 1e-4);
    let f0 = vec3<f32>(MATERIAL_F0);
    let origin = v.wpos + UP * 0.012;
    var disk = vec2<f32>(0.0);
    var key_dir = scene.key_ldr.xyz;
    var fill_dir = scene.fill_lines.xyz;
    var shadow = 1.0;
    var fill_visibility = visibility;
    if (TRACING) {
        disk = light_disk(v.clip.xy);
        key_dir = scatter(key_dir, disk * SOFTBOX_TAN_RADIUS);
        fill_dir = scatter(fill_dir, disk * 0.19);
        shadow = unblocked(origin, n, key_dir);
        fill_visibility = unblocked(origin, n, fill_dir);
    } else {
        shadow = shadow_factor(v.wpos, UP);
    }
    var lit = direct_lobe(n, view, key_dir, wood.rgb, f0, varnish, vec3<f32>(0.0), varnish)
            * KEY_COLOUR * shadow * key_falloff(p);
    lit += direct_lobe(n, view, fill_dir, wood.rgb, f0, varnish, vec3<f32>(0.0), varnish)
         * FILL_COLOUR * fill_visibility;
    lit += wood.rgb * env_irradiance(n) * visibility;

    let reflected_view = reflect(-view, n);
    var radiance = env_radiance(reflected_view, varnish) * visibility;
    if (TRACING) {
        let ray = scatter(reflected_view, disk * (1.8 * varnish * varnish));
        if (ray.z > 0.0) { radiance = bounce_radiance(origin, ray, radiance); }
    } else if (scene.toggles.z > 0.5) {
        let mirror = textureSampleLevel(t_screen, s_screen, uv, 0.0);
        let reflected = mirror.rgb / max(mirror.a, 1e-4);
        let coverage = clamp(mirror.a * REFLECTION_STRENGTH, 0.0, 1.0);
        radiance = mix(radiance, reflected, coverage);
    }
    lit = lit + ibl_specular(radiance, f0, varnish, nv, 1.0);

    return scene_out(mix(backdrop, lit, presence));
}
"#;

const POST_BINDINGS: &str = r#"
struct Post {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    target_size: vec2<f32>,
    direction: vec2<f32>,
    origin: vec2<f32>,
    near_far: vec2<f32>,
    params: vec4<f32>,
    flags: vec4<f32>,
    source_texel: vec4<f32>,
}

@group(0) @binding(0) var<uniform> post: Post;
@group(0) @binding(1) var t_source: texture_2d<f32>;
@group(0) @binding(2) var s_linear: sampler;
@group(0) @binding(3) var t_aux: texture_2d<f32>;
@group(0) @binding(4) var t_previous: texture_2d<f32>;
@group(0) @binding(5) var t_depth: texture_depth_2d;
@group(0) @binding(6) var s_depth: sampler;

fn post_texel() -> vec2<f32> {
    return 1.0 / max(post.target_size, vec2<f32>(1.0));
}

fn source_texel() -> vec2<f32> {
    return post.source_texel.xy;
}

fn post_uv(frag: vec2<f32>) -> vec2<f32> {
    return (frag - post.origin) * post_texel();
}

fn depth_at(uv: vec2<f32>) -> f32 {
    return textureSampleLevel(t_depth, s_depth, uv, 0);
}

fn view_depth(uv: vec2<f32>) -> f32 {
    let near = post.near_far.x;
    let far = post.near_far.y;
    return near * far / max(far - depth_at(uv) * (far - near), 1e-6);
}

fn source_at(uv: vec2<f32>) -> vec4<f32> {
    return textureSampleLevel(t_source, s_linear, uv, 0.0);
}

struct FullscreenOut {
    @builtin(position) clip: vec4<f32>,
}

@vertex
fn vs_fullscreen(@builtin(vertex_index) index: u32) -> FullscreenOut {
    var out: FullscreenOut;
    let p = vec2<f32>(f32((index << 1u) & 2u), f32(index & 2u));
    out.clip = vec4<f32>(p * 2.0 - 1.0, 0.0, 1.0);
    return out;
}
"#;

const OCCLUSION_ENTRY_POINT: &str = r#"
const OCCLUSION_GOLDEN_ANGLE: f32 = 2.39996323;

struct Reconstructed {
    world: vec3<f32>,
    depth: f32,
}

fn world_at(uv: vec2<f32>) -> Reconstructed {
    var out: Reconstructed;
    out.depth = depth_at(uv);
    let clip = vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, out.depth, 1.0);
    let world = post.inv_view_proj * clip;
    out.world = world.xyz / world.w;
    return out;
}

fn ndc_to_uv(ndc: vec2<f32>) -> vec2<f32> {
    return vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
}

fn gradient_noise(p: vec2<f32>) -> f32 {
    return fract(52.9829189 * fract(dot(p, vec2<f32>(0.06711056, 0.00583715))));
}

struct Basis {
    tangent: vec3<f32>,
    bitangent: vec3<f32>,
}

fn tangent_basis(n: vec3<f32>) -> Basis {
    var out: Basis;
    let up = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 0.0, 1.0), abs(n.z) < 0.999);
    out.tangent = normalize(cross(up, n));
    out.bitangent = cross(n, out.tangent);
    return out;
}

@fragment
fn fs_occlusion(v: FullscreenOut) -> @location(0) vec4<f32> {
    let uv = v.clip.xy * post_texel();
    let centre = world_at(uv);
    if (centre.depth >= 1.0) {
        return vec4<f32>(1.0);
    }
    let origin = centre.world;
    let eye = post.eye.xyz;
    let radius = post.params.x;
    let samples = i32(post.flags.x);
    let bounce_enabled = post.flags.z;

    let n = normalize(textureSampleLevel(t_aux, s_linear, uv, 0.0).rgb * 2.0 - 1.0);
    let origin_dist = distance(origin, eye);
    var occlusion = 0.0;
    var bent = n * ((2.0 / 3.0) * f32(samples));
    var bounce = vec3<f32>(0.0);
    let basis = tangent_basis(n);
    let rotation = gradient_noise(v.clip.xy + vec2<f32>(post.flags.y * 5.588238));
    let lifted = origin + n * radius * 0.02;
    for (var i = 0; i < 32; i = i + 1) {
        if (i >= samples) {
            break;
        }
        let slice = (f32(i) + 0.5) / f32(samples);
        let angle = (f32(i) + rotation) * OCCLUSION_GOLDEN_ANGLE;
        let ring = sqrt(slice);
        let dir = basis.tangent * (cos(angle) * ring)
                + basis.bitangent * (sin(angle) * ring)
                + n * sqrt(max(1.0 - slice, 0.0));
        let reach_sample = fract(slice * 7.0 + rotation);
        let span = 0.13 + 3.4 * reach_sample * reach_sample;
        let sample_pos = lifted + dir * radius * span;
        let clip = post.view_proj * vec4<f32>(sample_pos, 1.0);
        if (clip.w <= 1e-5) {
            continue;
        }
        let sample_uv = ndc_to_uv(clip.xy / clip.w);
        if (sample_uv.x < 0.0 || sample_uv.x > 1.0
         || sample_uv.y < 0.0 || sample_uv.y > 1.0) {
            continue;
        }
        let surface = world_at(sample_uv);
        if (surface.depth >= 1.0) {
            continue;
        }
        let surface_dist = distance(surface.world, eye);
        let sample_dist = distance(sample_pos, eye);
        if (surface_dist < sample_dist - radius * 0.03) {
            let range = smoothstep(
                0.0,
                1.0,
                radius * max(1.0, span) / max(abs(origin_dist - surface_dist), 1e-4)
            );
            occlusion = occlusion + range;
            bent = bent - dir * range;
            if (bounce_enabled > 0.5) {
                let toward = surface.world - origin;
                let reach = length(toward);
                var facing = 0.0;
                if (reach > 1e-5) {
                    let emitter = textureSampleLevel(t_aux, s_linear, sample_uv, 0.0).rgb * 2.0 - 1.0;
                    let ray = toward / reach;
                    facing = max(dot(n, ray), 0.0) * max(dot(emitter, -ray), 0.0);
                }
                let history = textureSampleLevel(t_previous, s_linear, sample_uv, 0.0).rgb;
                if (dot(history, vec3<f32>(1.0)) < GI_BOUNCE_HISTORY_CEILING) {
                    bounce = bounce + history * range * facing;
                }
            }
        }
    }
    let ao = 1.0 - occlusion / f32(samples);
    let bent_normal = select(n, bent * inverseSqrt(max(dot(bent, bent), 1e-8)), dot(n, bent) > 1e-4);
    let indirect = env_irradiance(bent_normal) * ao
                 + bounce * GI_BOUNCE_STRENGTH / f32(samples);
    return vec4<f32>(indirect, ao);
}
"#;

const POST_ENTRY_POINTS: &str = r#"
@fragment
fn fs_bilateral_blur(v: FullscreenOut) -> @location(0) vec4<f32> {
    let texel = post_texel();
    let uv = v.clip.xy * texel;
    if (post.flags.x > 0.5 && depth_at(uv) >= 1.0) {
        return vec4<f32>(1.0);
    }
    let centre = view_depth(uv);
    let tolerance = post.params.y;
    var sum = source_at(uv);
    var weight = 1.0;
    for (var i = 1; i <= 4; i = i + 1) {
        let falloff = exp(-f32(i * i) * 0.14);
        for (var side = 0; side < 2; side = side + 1) {
            let side_sign = select(-1.0, 1.0, side == 0);
            let at = uv + post.direction * texel * f32(i) * side_sign;
            let w = falloff * exp(-abs(view_depth(at) - centre) / max(tolerance, 1e-4));
            sum = sum + source_at(at) * w;
            weight = weight + w;
        }
    }
    return sum / max(weight, 1e-4);
}

const BLUR_MAX_TAPS: i32 = 12;

@fragment
fn fs_gaussian_blur(v: FullscreenOut) -> @location(0) vec4<f32> {
    let texel = post_texel();
    let uv = v.clip.xy * texel;
    let sigma = max(post.params.x, 1e-3);
    let reach = sigma * 3.0;
    var sum = source_at(uv);
    var weight = 1.0;
    for (var i = 1; i <= BLUR_MAX_TAPS; i = i + 1) {
        let offset = f32(i);
        if (offset > reach) {
            break;
        }
        let w = exp(-0.5 * offset * offset / (sigma * sigma));
        let walk = post.direction * texel * offset;
        sum = sum + source_at(uv + walk) * w;
        sum = sum + source_at(uv - walk) * w;
        weight = weight + 2.0 * w;
    }
    return sum / max(weight, 1e-4);
}

@fragment
fn fs_bloom_bright(v: FullscreenOut) -> @location(0) vec4<f32> {
    let uv = v.clip.xy * post_texel();
    let c = source_at(uv).rgb;
    let brightness = max(c.r, max(c.g, c.b));
    let knee = max(BLOOM_THRESHOLD * BLOOM_KNEE, 1e-4);
    var soft = clamp(brightness - BLOOM_THRESHOLD + knee, 0.0, 2.0 * knee);
    soft = soft * soft / (4.0 * knee);
    let contribution = max(soft, brightness - BLOOM_THRESHOLD) / max(brightness, 1e-4);
    return vec4<f32>(c * contribution, 1.0);
}

@fragment
fn fs_resolve(v: FullscreenOut) -> @location(0) vec4<f32> {
    let texel = post_texel();
    let uv = v.clip.xy * texel;
    var c = source_at(uv).rgb;
    if (post.flags.z > 0.5) {
        c = c + textureSampleLevel(t_aux, s_linear, uv, 0.0).rgb * BLOOM_INTENSITY;
    }
    let radial = (uv - 0.5) * 2.0;
    let lens = 1.0 + 0.25 * VIGNETTE_STRENGTH * dot(radial, radial) / (VIGNETTE_RADIUS * VIGNETTE_RADIUS);
    c /= lens * lens;
    return vec4<f32>(scene_rgb(c, post.flags.w), 1.0);
}

fn blit_out(rgb: vec3<f32>) -> vec4<f32> {
    return vec4<f32>(select(rgb, decode_srgb(rgb), post.flags.x > 0.5), 1.0);
}

@fragment
fn fs_copy(v: FullscreenOut) -> @location(0) vec4<f32> {
    return blit_out(source_at(post_uv(v.clip.xy)).rgb);
}

const EDGE_THRESHOLD: f32 = 0.125;
const EDGE_THRESHOLD_MIN: f32 = 0.0312;
const DIRECTION_REDUCE: f32 = 0.125;
const DIRECTION_REDUCE_MIN: f32 = 0.0078125;
const SPAN_MAX: f32 = 8.0;

fn luma(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.299, 0.587, 0.114));
}

@fragment
fn fs_fxaa(v: FullscreenOut) -> @location(0) vec4<f32> {
    let texel = source_texel();
    let uv = post_uv(v.clip.xy);
    let rgb_m = source_at(uv).rgb;
    let luma_m = luma(rgb_m);
    let luma_n = luma(source_at(uv + vec2<f32>(0.0, texel.y)).rgb);
    let luma_s = luma(source_at(uv - vec2<f32>(0.0, texel.y)).rgb);
    let luma_e = luma(source_at(uv + vec2<f32>(texel.x, 0.0)).rgb);
    let luma_w = luma(source_at(uv - vec2<f32>(texel.x, 0.0)).rgb);
    let luma_min = min(luma_m, min(min(luma_n, luma_s), min(luma_e, luma_w)));
    let luma_max = max(luma_m, max(max(luma_n, luma_s), max(luma_e, luma_w)));
    let range = luma_max - luma_min;
    if (range < max(EDGE_THRESHOLD_MIN, luma_max * EDGE_THRESHOLD)) {
        return blit_out(rgb_m);
    }

    let luma_nw = luma(source_at(uv + vec2<f32>(-texel.x, texel.y)).rgb);
    let luma_ne = luma(source_at(uv + vec2<f32>(texel.x, texel.y)).rgb);
    let luma_sw = luma(source_at(uv + vec2<f32>(-texel.x, -texel.y)).rgb);
    let luma_se = luma(source_at(uv + vec2<f32>(texel.x, -texel.y)).rgb);

    var dir = vec2<f32>(
        -((luma_nw + luma_ne) - (luma_sw + luma_se)),
        ((luma_nw + luma_sw) - (luma_ne + luma_se))
    );
    let reduction = max(
        (luma_nw + luma_ne + luma_sw + luma_se) * 0.25 * DIRECTION_REDUCE,
        DIRECTION_REDUCE_MIN
    );
    let rcp = 1.0 / (min(abs(dir.x), abs(dir.y)) + reduction);
    dir = clamp(dir * rcp, vec2<f32>(-SPAN_MAX), vec2<f32>(SPAN_MAX)) * texel;

    let inner = 0.5 * (
        source_at(uv + dir * (1.0 / 3.0 - 0.5)).rgb
      + source_at(uv + dir * (2.0 / 3.0 - 0.5)).rgb
    );
    let outer = inner * 0.5 + 0.25 * (
        source_at(uv - dir * 0.5).rgb
      + source_at(uv + dir * 0.5).rgb
    );
    let luma_outer = luma(outer);
    return blit_out(select(outer, inner, luma_outer < luma_min || luma_outer > luma_max));
}
"#;

const LINE_MODULE: &str = r#"
struct Line {
    view_proj: mat4x4<f32>,
    half_vp: vec2<f32>,
    width: f32,
    alpha: f32,
    settings: vec4<f32>,
}

@group(0) @binding(0) var<uniform> line: Line;

struct LineIn {
    @location(0) p0: vec3<f32>,
    @location(1) p1: vec3<f32>,
    @location(2) color: vec3<f32>,
    @location(3) end: f32,
    @location(4) side: f32,
}

struct LineOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
    @location(1) across: f32,
    @location(2) half_width: f32,
}

@vertex
fn vs_line(v: LineIn) -> LineOut {
    let c0 = line.view_proj * vec4<f32>(v.p0, 1.0);
    let c1 = line.view_proj * vec4<f32>(v.p1, 1.0);
    let c = select(c1, c0, v.end < 0.5);
    let s0 = c0.xy / max(abs(c0.w), 1e-4) * line.half_vp;
    let s1 = c1.xy / max(abs(c1.w), 1e-4) * line.half_vp;
    let d = s1 - s0;
    let len = length(d);
    var dir = vec2<f32>(1.0, 0.0);
    if (len > 1e-6) {
        dir = d / len;
    }
    let nrm = vec2<f32>(-dir.y, dir.x);
    let half_w = 0.5 * line.width;
    let ext = half_w + 1.0;

    var out: LineOut;
    out.clip = vec4<f32>(
        c.xy + nrm * v.side * ext / line.half_vp * c.w,
        c.z,
        c.w
    );
    out.color = v.color;
    out.across = v.side * ext;
    out.half_width = half_w;
    return out;
}

@fragment
fn fs_line(v: LineOut) -> @location(0) vec4<f32> {
    let d = abs(v.across);
    let aa = fwidth(d);
    let a = 1.0 - smoothstep(v.half_width - aa, v.half_width + aa, d);
    if (a <= 0.0) {
        discard;
    }
    let rgb = select(decode_srgb(v.color) * LINE_HDR_GAIN, v.color, line.settings.x > 0.5);
    return vec4<f32>(rgb, a * line.alpha);
}
"#;

pub fn scene_module(tracing: bool) -> String {
    use std::fmt::Write;
    // Orthographic depth spans (depth_margin + 2) radii; UV spans two.
    let mut softbox = format!("const SHADOW_DEPTH_TO_WIDTH: f32 = {:.6};\nconst SOFTBOX_TAN_RADIUS: f32 = 0.24;\nconst SOFTBOX_DISK = array<vec2<f32>, 24>(\n", (scene::SHADOW_DEPTH_MARGIN + 2.0) * 0.5);
    for i in 0..24 {
        let r = ((i as f32 + 0.5) / 24.0).sqrt();
        let (s, c) = (i as f32 * 2.399_963_1).sin_cos();
        writeln!(softbox, "vec2<f32>({:.7}, {:.7}),", r * c, r * s).unwrap();
    }
    softbox.push_str(");\n");
    format!(
        "const TRACING: bool = {tracing};\n{softbox}{}{}{}{}{}{}",
        constants(),
        COLOUR_PRELUDE,
        BRDF_PRELUDE,
        LAYER_PRELUDE,
        SCENE_BINDINGS,
        SCENE_ENTRY_POINTS
    )
}

pub fn post_module() -> String {
    format!(
        "{}{}{}{}{}",
        constants(),
        COLOUR_PRELUDE,
        POST_BINDINGS,
        OCCLUSION_ENTRY_POINT,
        POST_ENTRY_POINTS
    )
}

pub fn line_module() -> String {
    format!("{}{}{}", constants(), COLOUR_PRELUDE, LINE_MODULE)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene_module() -> String {
        super::scene_module(false)
    }

    fn every_module() -> [(&'static str, String); 4] {
        [
            ("scene", scene_module()),
            ("traced scene", super::scene_module(true)),
            ("post", post_module()),
            ("line", line_module()),
        ]
    }

    fn validate(source: &str) -> naga::valid::ModuleInfo {
        let module = naga::front::wgsl::parse_str(source)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(source)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .unwrap_or_else(|e| panic!("{e:?}"))
    }

    #[test]
    fn every_module_parses_and_validates_as_wgsl() {
        for (name, source) in every_module() {
            let module = naga::front::wgsl::parse_str(&source)
                .unwrap_or_else(|e| panic!("{name}: {}", e.emit_to_string(&source)));
            naga::valid::Validator::new(
                naga::valid::ValidationFlags::all(),
                naga::valid::Capabilities::empty(),
            )
            .validate(&module)
            .unwrap_or_else(|e| panic!("{name}: {e:?}"));
        }
    }

    #[test]
    fn the_modules_declare_exactly_the_entry_points_the_pipelines_ask_for() {
        for (name, source) in every_module() {
            let entries: &[&str] = match name {
                "scene" | "traced scene" => &["vs_mesh", "fs_depth_normal", "fs_mesh", "vs_backdrop", "fs_backdrop", "vs_floor", "fs_floor"],
                "post" => &[
                    "vs_fullscreen",
                    "fs_occlusion",
                    "fs_bilateral_blur",
                    "fs_gaussian_blur",
                    "fs_bloom_bright",
                    "fs_resolve",
                    "fs_copy",
                    "fs_fxaa",
                ],
                "line" => &["vs_line", "fs_line"],
                _ => panic!("unknown module {name}"),
            };
            let module = naga::front::wgsl::parse_str(&source).expect("valid wgsl");
            let found: Vec<&str> =
                module.entry_points.iter().map(|e| e.name.as_str()).collect();
            for entry in entries {
                assert!(found.contains(entry), "{name} is missing {entry}, has {found:?}");
            }
        }
    }

    #[test]
    fn the_shaded_surfaces_carry_the_scene_constants_and_the_shared_helpers() {
        let source = scene_module();
        assert!(source.contains("const PI: f32"));
        assert!(source.contains("fn present(linear_colour: vec3<f32>)"));
        assert!(source.contains("fn shadow_factor(wpos: vec3<f32>"));
        assert!(source.contains("fn backdrop_linear(uv: vec2<f32>)"));
        validate(&source);
    }

    #[test]
    fn the_post_chain_does_not_drag_in_the_lighting_helpers_it_never_calls() {
        let source = post_module();
        assert!(!source.contains("sampler_comparison"));
        assert!(!source.contains("fn direct_lobe("));
        assert!(!source.contains("fn shadow_factor("));
    }

    #[test]
    fn scene_constants_reach_the_shader_as_literals_rather_than_uniforms() {
        let source = scene_module();
        assert!(source.contains(&format!("{:.4}", scene::MATERIAL_ROUGHNESS)));
        assert!(source.contains(&format!("{:.6}", scene::KEY_COLOUR.x)));
        assert!(post_module().contains(&format!("{:.4}", scene::VIGNETTE_STRENGTH)));
        assert!(post_module().contains(&format!("{:.4}", scene::BLOOM_THRESHOLD)));
        assert!(line_module().contains(&format!("{:.4}", scene::LINE_HDR_GAIN)));
    }

    #[test]
    fn the_shadow_offset_is_taken_in_world_units_not_texture_coordinates() {
        let source = scene_module();
        assert!(source.contains("let normal_offset = scene.shadow.z"));
        assert!(source.contains("wpos + n * normal_offset"));
    }

    #[test]
    fn the_shadow_lookup_survives_the_non_uniform_branch_that_precedes_it() {
        let source = scene_module();
        assert!(
            source.contains("textureSampleCompareLevel("),
            "the plain compare sample requires uniform control flow, which the \
             out-of-frustum early return breaks",
        );
        assert!(!source.contains("textureSampleCompare("));
    }

    #[test]
    fn every_texture_read_takes_an_explicit_level_so_loops_may_branch() {
        for (name, source) in every_module() {
            let plain = source.matches("textureSample(").count();
            assert_eq!(
                plain, 0,
                "{name} samples without a level, which is undefined in non-uniform control flow",
            );
        }
    }

    #[test]
    fn the_floor_undoes_the_reflections_premultiplied_coverage_before_mixing() {
        assert!(scene_module().contains("mirror.rgb / max(mirror.a"));
    }

    #[test]
    fn the_planar_reflection_enters_through_the_specular_lobe_not_as_an_overlay() {
        let source = scene_module();
        assert!(
            source.contains("radiance = mix(radiance, reflected, coverage)"),
            "the mirror image must replace the environment radiance the specular lobe samples",
        );
        assert!(
            !source.contains("lit = mix(lit, reflected"),
            "lerping the whole radiance toward the mirror image paints it on as a decal",
        );
        assert!(source.contains("ibl_specular(radiance,"));
    }

    #[test]
    fn ambient_specular_is_never_darkened_by_the_directional_shadow() {
        let source = scene_module();
        assert!(!source.contains("ibl_specular(radiance, f0, varnish, nv, shadow)"));
        assert!(source.contains("ibl_specular(radiance, f0, varnish, nv, 1.0)"));
    }

    #[test]
    fn the_image_based_specular_carries_occlusion_and_multiple_scattering() {
        let source = scene_module();
        assert!(source.contains("fn specular_occlusion(nv: f32, ao: f32, roughness: f32)"));
        assert!(source.contains("fn energy_compensation(f0: vec3<f32>, dfg: vec2<f32>)"));
        assert!(source.contains("* energy_compensation(f0, dfg)"));
        assert!(source.contains("* specular_occlusion(nv, ao, roughness)"));
    }

    #[test]
    fn layer_lines_march_the_relief_rather_than_only_tinting_the_normal() {
        let source = scene_module();
        assert!(source.contains("fn layer_march("));
        assert!(source.contains("layer_self_shadow(wpos, n, key_dir, lines, atten)"));
        assert!(source.contains(&format!("{:.4}", scene::LAYER_HEIGHT)));
    }

    fn attenuation(footprint: f32) -> f32 {
        let reach = footprint * scene::LAYER_SHADING_HARMONICS;
        if reach >= 1.0 {
            return 0.0;
        }
        let x = std::f32::consts::PI * reach;
        if x < 1e-4 { 1.0 } else { x.sin() / x }
    }

    fn layer_roughness(base: f32, facing: f32, atten: f32) -> f32 {
        let amplitude =
            8.0 * scene::LAYER_RELIEF * facing / scene::LAYER_HEIGHT;
        let lost = amplitude * amplitude * (1.0 - atten * atten) / 7.0;
        let alpha = base * base;
        (alpha * alpha + 2.0 * lost).sqrt().sqrt()
    }

    #[test]
    fn the_prefilter_never_lets_the_bead_reappear_once_it_stops_resolving() {
        let mut previous = f32::INFINITY;
        for step in 0..=400 {
            let footprint = step as f32 * 0.02;
            let atten = attenuation(footprint);
            assert!(
                atten <= previous + 1e-6,
                "attenuation rose from {previous} to {atten} at a footprint of {footprint}; \
                 the sinc sidelobes past the first zero revive the layer lines at distance",
            );
            assert!((0.0..=1.0).contains(&atten));
            previous = atten;
        }
        assert_eq!(attenuation(0.0), 1.0);
        assert_eq!(attenuation(1.0), 0.0);
        assert_eq!(attenuation(2.5), 0.0);
    }

    #[test]
    fn the_band_limit_is_set_by_the_harmonics_the_shading_carries_not_the_bead() {
        assert!(
            scene::LAYER_SHADING_HARMONICS > 1.0,
            "the parallax march, the self-shadow max and the specular response to a 29 degree \
             normal sweep are all nonlinear, so they carry overtones of the bead; limiting only \
             the fundamental leaves those overtones aliasing as moire at medium distance",
        );
        let cutoff = 1.0 / scene::LAYER_SHADING_HARMONICS;
        assert_eq!(attenuation(cutoff), 0.0);
        assert!(
            attenuation(cutoff * 0.5) > 0.0,
            "the relief must still resolve while a bead spans several pixels",
        );
    }

    #[test]
    fn the_filtered_modulation_becomes_roughness_by_its_own_lost_variance() {
        let base = scene::MATERIAL_ROUGHNESS;
        assert!(
            (layer_roughness(base, 1.0, 1.0) - base).abs() < 1e-5,
            "a fully resolved bead has lost no variance and must not add roughness",
        );
        assert!(
            (layer_roughness(base, 0.0, 0.0) - base).abs() < 1e-5,
            "a face with no layer lines must shade at the plain material roughness",
        );
        let smeared = layer_roughness(base, 1.0, 0.0);
        assert!(smeared > base, "fully filtered relief must roughen the surface, got {smeared}");
        let mut previous = base;
        for step in 0..=20 {
            let atten = 1.0 - step as f32 / 20.0;
            let roughness = layer_roughness(base, 1.0, atten);
            assert!(roughness >= previous - 1e-6, "roughness must rise as detail is lost");
            previous = roughness;
        }
    }

    #[test]
    fn the_roughness_compensation_tracks_the_relief_it_is_standing_in_for() {
        let base = scene::MATERIAL_ROUGHNESS;
        let shallow = layer_roughness(base, 0.5, 0.0);
        let full = layer_roughness(base, 1.0, 0.0);
        assert!(
            full > shallow,
            "a steeper bead hides more slope variance, so it must roughen more; a fixed \
             constant would compensate the same regardless of LAYER_RELIEF or LAYER_HEIGHT",
        );
    }

    #[test]
    fn the_shader_derives_its_roughness_rather_than_adding_a_tuned_constant() {
        let source = scene_module();
        assert!(source.contains("fn layer_roughness(base: f32, facing: f32, atten: f32)"));
        assert!(source.contains("roughness = min(1.0, layer_roughness(roughness, lines, atten));"));
        assert!(!source.contains("LAYER_SPECULAR_SPREAD"));
    }

    #[test]
    fn the_only_derivative_in_the_mesh_shader_sits_in_uniform_control_flow() {
        let source = scene_module();
        let derivative = source.find("fwidth").expect("the band limit takes a derivative");
        let branch = source.find("if (lines > 0.0)").expect("the relief branch exists");
        assert!(derivative < branch);
    }

    fn select_arguments(source: &str) -> Vec<String> {
        let mut out = Vec::new();
        let bytes: Vec<char> = source.chars().collect();
        let mut at = 0;
        while let Some(found) = source[at..].find("select(") {
            let start = at + found + "select(".len();
            let mut depth = 1;
            let mut end = start;
            while end < bytes.len() && depth > 0 {
                match bytes[end] {
                    '(' => depth += 1,
                    ')' => depth -= 1,
                    _ => {}
                }
                end += 1;
            }
            out.push(source[start..end.saturating_sub(1).max(start)].to_string());
            at = start;
        }
        out
    }

    #[test]
    fn no_select_guards_a_division_it_has_already_evaluated() {
        for (name, source) in every_module() {
            for argument in select_arguments(&source) {
                assert!(
                    !argument.contains('/'),
                    "{name}: `select` evaluates every operand, so it cannot stand in for a \
                     branch around a division -- the divide happens either way and a zero \
                     denominator poisons the frame. Use `if`. Offending call: select({argument})",
                );
            }
        }
    }

    #[test]
    fn the_tone_curve_maps_the_peak_channel_rather_than_each_one() {
        for (name, source) in every_module() {
            if !source.contains("fn tonemap") {
                continue;
            }
            assert!(
                source.contains("let peak = max(x.r, max(x.g, x.b));")
                    && source.contains("let mapped = tone_curve(peak);"),
                "{name}: running the curve per channel compresses the channels unevenly, so \
                 every bright reflection loses its hue and clips to white. Map the peak \
                 channel and carry the other two along in proportion.",
            );
        }
    }

    #[test]
    fn the_bounce_refuses_a_history_sample_it_cannot_trust() {
        let source = post_module();
        assert!(
            source.contains("dot(history, vec3<f32>(1.0)) < GI_BOUNCE_HISTORY_CEILING"),
            "the bounce reads the frame it just wrote, so one non-finite pixel would seed \
             itself forever and spread by the sample radius every frame; every comparison \
             against a NaN is false, which is what rejects it here",
        );
    }

    #[test]
    fn the_edge_filter_steps_by_a_texel_of_what_it_samples_not_of_where_it_lands() {
        let source = post_module();
        let fxaa = source
            .split_once("fn fs_fxaa")
            .expect("the post module defines the edge filter")
            .1
            .to_string();
        assert!(
            fxaa.contains("let texel = source_texel();"),
            "fs_fxaa must step by the source's texel, so a scene rendered smaller than the \
             rectangle it is blitted into is still filtered a texel at a time"
        );
    }

    #[test]
    fn the_final_blit_is_told_where_its_viewport_starts() {
        let source = post_module();
        assert!(source.contains("fn post_uv(frag: vec2<f32>)"));
        assert!(
            source.contains("(frag - post.origin)"),
            "the builtin position is a framebuffer coordinate; a panel-offset viewport \
             samples past 1.0 and clamps the edge texel across the image",
        );
        assert!(source.contains("post_uv(v.clip.xy)"));
    }

    #[test]
    fn the_blit_hands_a_linear_target_the_encoding_the_hardware_expects() {
        assert!(
            post_module().contains("select(rgb, decode_srgb(rgb), post.flags.x > 0.5)"),
            "an srgb destination re-encodes on write, so the already-encoded resolve \
             output has to be decoded first or it gamma-shifts",
        );
    }

    #[test]
    fn layer_lines_fade_out_on_surfaces_the_nozzle_never_walls() {
        let source = scene_module();
        assert!(source.contains("let facing = 1.0 - abs(n.z);"));
        assert!(source.contains("smoothstep(LAYER_FACING_FADE, 1.0, facing)"));
    }

    #[test]
    fn both_surfaces_share_one_image_based_specular_path() {
        let source = scene_module();
        assert_eq!(source.matches("lit = lit + ibl_specular(").count(), 2);
    }

    #[test]
    fn the_backdrop_focus_is_still_measured_up_the_screen() {
        assert!(
            scene_module().contains("let from_bottom = vec2<f32>(uv.x, 1.0 - uv.y);"),
            "the builtin position runs down the screen where gl_FragCoord ran up it, \
             so the focus constant has to be read against a flipped axis",
        );
    }

    const BLUR_MAX_TAPS: i32 = 12;

    fn blur_taps(sigma: f32) -> Vec<(f32, f32)> {
        let reach = sigma * 3.0;
        let mut taps = vec![(0.0, 1.0)];
        for i in 1..=BLUR_MAX_TAPS {
            let offset = i as f32;
            if offset > reach {
                break;
            }
            taps.push((offset, (-0.5 * offset * offset / (sigma * sigma)).exp()));
        }
        taps
    }

    #[test]
    fn the_shared_blur_walks_one_texel_at_a_time_so_an_edge_cannot_replicate() {
        let source = post_module();
        assert!(source.contains(&format!("const BLUR_MAX_TAPS: i32 = {BLUR_MAX_TAPS};")));
        assert!(
            source.contains("let offset = f32(i);"),
            "the tap stride must be one texel; the linear-sampling offsets 1.3846/3.2308 fold \
             two texels into one tap and are only valid at that stride, so scaling them by a \
             radius leaves gaps that convolve a silhouette into displaced copies of its edge",
        );
        assert!(!source.contains("1.3846153846"));
        assert!(source.contains("post.direction * texel * offset"));
    }

    #[test]
    fn every_blur_radius_the_renderer_asks_for_is_sampled_without_gaps() {
        for radius in [scene::BLOOM_BLUR_RADIUS, scene::REFLECTION_GLOSS_RADIUS] {
            let taps = blur_taps(radius);
            assert!(taps.len() > 1, "radius {radius} must reach past its own centre");
            for pair in taps.windows(2) {
                assert!(
                    pair[1].0 - pair[0].0 <= 1.0,
                    "a gap wider than one texel leaves the source undersampled at radius {radius}",
                );
                assert!(pair[1].1 < pair[0].1, "weights must fall off with distance");
            }
            let outermost = taps.last().expect("a tap").0;
            assert!(
                outermost >= radius,
                "radius {radius} truncates at {outermost} texels, inside its own lobe",
            );
        }
    }

    #[test]
    fn the_shared_blur_preserves_energy_at_every_radius_it_is_given() {
        for radius in [scene::BLOOM_BLUR_RADIUS, scene::REFLECTION_GLOSS_RADIUS, 4.0] {
            let taps = blur_taps(radius);
            let total: f32 = taps.iter().map(|(offset, w)| if *offset == 0.0 { *w } else { 2.0 * w }).sum();
            assert!(total > 0.0);
            assert!(
                post_module().contains("return sum / max(weight, 1e-4);"),
                "normalising by the weight actually accumulated is what keeps a truncated \
                 kernel from darkening or brightening the image",
            );
        }
    }

    #[test]
    fn the_blur_carries_coverage_so_a_premultiplied_reflection_survives_it() {
        let source = post_module();
        let body = source
            .split("fn fs_gaussian_blur")
            .nth(1)
            .and_then(|rest| rest.split("\n@fragment").next())
            .expect("the blur has a body");
        assert!(!body.contains(".rgb"));
        assert!(!body.contains("vec4<f32>(sum, 1.0)"));
    }

    #[test]
    fn the_depth_reconstruction_reads_the_zero_to_one_range_webgpu_hands_it() {
        let source = post_module();
        assert!(
            source.contains("near * far / max(far - depth_at(uv) * (far - near), 1e-6)"),
            "the gl remap of a minus-one-to-one depth would double the near plane",
        );
        assert!(!source.contains("depth * 2.0 - 1.0"));
        assert!(source.contains("out.depth, 1.0)"));
    }

    #[test]
    fn no_shader_source_carries_a_comment() {
        for (name, source) in every_module() {
            assert!(
                !source.contains("//"),
                "{name}: shader sources in this repository carry no comments",
            );
            assert!(!source.contains("/*"), "{name}");
        }
    }
}
