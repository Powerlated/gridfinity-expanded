//! Shared macOS-style neutral palette, typography and control metrics for the desktop and browser editor.

use eframe::egui::{
    self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Margin, Stroke,
    TextStyle,
};

/// Converts an RGB hexadecimal value to an opaque egui color.
const fn hex(rgb: u32) -> Color32 {
    Color32::from_rgb((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8)
}

/// Neutral surface scale, from readable foreground to recessed canvas.
pub const DARK_0: Color32 = hex(0xe5e5e7);
pub const DARK_1: Color32 = hex(0xc5c5c7);
pub const DARK_2: Color32 = hex(0x98989d);
pub const DARK_3: Color32 = hex(0x707074);
pub const DARK_4: Color32 = hex(0x49494b);
pub const DARK_5: Color32 = hex(0x464648);
pub const DARK_6: Color32 = hex(0x323234);
pub const DARK_7: Color32 = hex(0x28282a);
pub const DARK_8: Color32 = hex(0x202022);

pub const BLUE: Color32 = hex(0x0a84ff);
pub const BLUE_LIGHT: Color32 = hex(0x64aaff);
pub const GREEN: Color32 = hex(0x40c057);
pub const YELLOW: Color32 = hex(0xfcc419);
pub const RED: Color32 = hex(0xfa5252);
pub const RED_PALE: Color32 = hex(0xff8787);
pub const TEAL: Color32 = hex(0x20c997);
pub const TEAL_LIGHT: Color32 = hex(0x38d9a9);
pub const TEAL_PALE: Color32 = hex(0x63e6be);
pub const GRAY_3: Color32 = hex(0xdee2e6);
pub const GRAY_5: Color32 = hex(0xadb5bd);

/// The background of the side panels.
pub const BODY: Color32 = DARK_7;
/// The fill of a list entry or control within a panel.
pub const SURFACE: Color32 = DARK_6;
/// Panel edges and control borders.
pub const BORDER: Color32 = DARK_4;
/// Ordinary copy.
pub const TEXT: Color32 = DARK_0;
/// Hints, captions and units.
pub const TEXT_DIMMED: Color32 = DARK_2;
/// High-emphasis values and selected labels.
pub const TEXT_BRIGHT: Color32 = Color32::WHITE;

/// Standard control corner radius in logical pixels.
const RADIUS: u8 = 5;

/// Header height in logical pixels.
pub const HEADER_HEIGHT: f32 = 56.0;

/// Initial widths of the spatial editor and inspector in logical pixels.
pub const SIDEBAR_WIDTH: f32 = 340.0;
pub const SETTINGS_WIDTH: f32 = 320.0;

/// Control and heading sizes in logical pixels.
pub const FONT_XS: f32 = 13.0;
pub const FONT_SM: f32 = 14.0;

/// Inspector group and switch dimensions in logical pixels.
pub const GROUP_RADIUS: u8 = 10;
pub const GROUP_MARGIN: i8 = 10;
pub const GROUP_GAP: f32 = 4.0;
pub const SWITCH_SIZE: egui::Vec2 = egui::vec2(32.0, 20.0);
pub const SWITCH_INSET: f32 = 2.0;
pub const SWITCH_ROW_HEIGHT: f32 = 28.0;
pub const SWITCH_DURATION: f32 = 0.16;
pub const SWITCH_ON: Color32 = hex(0x34c759);
pub const FOCUS_WIDTH: f32 = 2.0;
pub const SLIDER_HEIGHT: f32 = 20.0;
pub const SLIDER_RADIUS_RATIO: f32 = 2.5;
pub const SLIDER_SHADOW: Color32 = Color32::from_black_alpha(35);
pub const SLIDER_SHADOW_OFFSET: egui::Vec2 = egui::vec2(0.0, 1.0);
pub const SLIDER_EDGE: Color32 = Color32::from_black_alpha(20);
pub const HAIRLINE: f32 = 0.5;
pub const WINDOW_CONTROL_SIZE: egui::Vec2 = egui::vec2(14.0, 22.0);
pub const WINDOW_CONTROL_RADIUS: f32 = 6.0;
pub const WINDOW_CLOSE: Color32 = hex(0xff5f57);
pub const WINDOW_MINIMIZE: Color32 = hex(0xfebc2e);
pub const WINDOW_ZOOM: Color32 = hex(0x28c840);
pub const WINDOW_CLOSE_GLYPH: Color32 = hex(0x4d0000);
pub const WINDOW_MINIMIZE_GLYPH: Color32 = hex(0x995700);
pub const WINDOW_ZOOM_GLYPH: Color32 = hex(0x006500);
/// The fill all three take while the window is not the focused one.
pub const WINDOW_INACTIVE: Color32 = hex(0x4f4f52);
pub const WINDOW_GLYPH_RADIUS: f32 = 2.5;
pub const WINDOW_EDGE: f32 = 6.0;
pub const WINDOW_MIN_SIZE: egui::Vec2 = egui::vec2(1080.0, 640.0);
pub const TOOLBAR_RADIUS: u8 = 16;
pub const TOOLBAR_CONTROL_HEIGHT: f32 = 28.0;
pub const PANEL_RADIUS: u8 = 16;
pub const PANEL_INSET: i8 = 6;
pub const ICON_SIZE: f32 = 18.0;
pub const ICON_STROKE: f32 = 1.35;
pub const ICON_CORNER_RADIUS: u8 = 2;

/// The shape of every rounded corner in the window. A corner is the quarter of
/// the superellipse `|dx/a|^n + |dy/a|^n = 1`: at `n = 2` that is the circular
/// arc, and above it the curve meets the straight run either side with
/// curvature zero rather than jumping to `1/r`, which is what a continuous
/// corner is. `SQUIRCLE_EXTENT` is how far along each edge a corner of nominal
/// radius `r` reaches, so a squircle of a stated radius covers the same corner
/// the platform's own continuous corner does.
pub const SQUIRCLE_EXPONENT: f32 = 5.0;
pub const SQUIRCLE_EXTENT: f32 = 1.2;

/// Seconds an appearance change takes to cross-fade the window, which is the
/// duration the platform's own light/dark transition runs for.
pub const THEME_FADE: f32 = 0.32;

/// Gaussian standard deviation in logical pixels applied to the scene beneath a material.
pub const MATERIAL_BLUR: f32 = 16.0;
/// Linear dimension reduction used by the shared scene blur.
pub const MATERIAL_DOWNSAMPLE: u32 = 4;

/// Opacity of the appearance tint each nesting level lays over the live scene.
/// A material always samples the scene rather than the surface it sits on, so a
/// nested level reads as a layer only while its tint is the heavier one.
pub const PANEL_TINT: f32 = 0.55;
pub const CHROME_TINT: f32 = 0.48;
/// What a light surface adds to that. Its backdrop is the same scene either
/// way, and a pale tint covers a dark scene less than a dark tint covers a
/// bright one, so without the boost the light appearance reads as grey glass.
pub const LIGHT_TINT_BOOST: f32 = 0.14;

/// Width in logical pixels of the refracting band inside a material's rim.
pub const MATERIAL_BEVEL: f32 = 13.0;
/// Largest backdrop displacement in logical pixels, reached at the rim itself.
pub const MATERIAL_REFRACTION: f32 = 9.0;
/// Depth of the shading just inside the rim away from the light.
pub const MATERIAL_INNER_SHADOW: f32 = 0.55;
/// Saturation applied to the blurred backdrop before it is tinted, which is
/// what keeps text legible over a scene rather than opacity.
pub const MATERIAL_SATURATION: f32 = 1.30;
/// Exponent applied to the backdrop after that, compressing highlights under a
/// dark surface and lifting shadows under a light one, so the ink of either
/// appearance keeps its contrast over a scene of any brightness.
pub const MATERIAL_DARK_VIBRANCY: f32 = 1.15;
pub const MATERIAL_LIGHT_VIBRANCY: f32 = 0.87;
/// Strength of the bright rim used by a dark material at its rounded edge.
pub const MATERIAL_DARK_EDGE: f32 = 0.34;
/// Strength of the bright rim used by a light material at its rounded edge.
pub const MATERIAL_LIGHT_EDGE: f32 = 0.46;

/// Soft shadows separating each material layer from what it floats over.
pub const PANEL_SHADOW: egui::Shadow = egui::Shadow {
    offset: [0, 8],
    blur: 28,
    spread: 0,
    color: Color32::from_black_alpha(52),
};
pub const CHROME_SHADOW: egui::Shadow = egui::Shadow {
    offset: [0, 4],
    blur: 16,
    spread: 0,
    color: Color32::from_black_alpha(46),
};

/// Inset of the floating tool cluster from the 3D view's own corner.
pub const VIEWER_TOOL_INSET: f32 = 10.0;

/// Height, horizontal padding and icon gap of a control, and the inset a
/// segmented control's selected cell keeps inside its own track. A control is
/// a capsule, so its radius is half its height rather than a constant.
pub const CONTROL_HEIGHT: f32 = 26.0;
pub const CONTROL_PADDING_X: f32 = 10.0;
pub const CONTROL_ICON_GAP: f32 = 5.0;
pub const SEGMENT_INSET: i8 = 2;
/// Coverage of a control's vibrant fill over the sheet it stands on, at rest,
/// under the pointer and while held. Apple's rule is that Liquid Glass does not
/// stack: a control on a glass sheet is a fill lifted out of the sheet's own
/// colour, and only a sheet floating over content is glass itself.
pub const VIBRANT_FILL: f32 = 0.55;
pub const VIBRANT_HOVER: f32 = 0.75;
pub const VIBRANT_PRESSED: f32 = 0.92;
/// Coverage of a recessed fill -- a segmented track, a numeric well -- which
/// reads as cut into the sheet rather than raised off it.
pub const VIBRANT_RECESS: f32 = 0.40;
/// The specular hairline along a vibrant fill's lit edge, and the hairline that
/// closes its outline.
pub const VIBRANT_EDGE: Color32 = Color32::from_rgba_premultiplied(46, 46, 46, 46);
pub const VIBRANT_BORDER: f32 = 0.55;

/// Overlay scrollbar metrics in logical pixels: the bar rides over the content
/// and shows nothing at all until the pointer is in the scroll area.
pub const SCROLLBAR_WIDTH: f32 = 8.0;
pub const SCROLLBAR_MIN_HANDLE: f32 = 24.0;
pub const SCROLLBAR_MARGIN: f32 = 2.0;
/// The scroll edge effect: how far content fades as it passes under a sheet's
/// own edge, and how much of it is taken away there.
pub const SCROLL_EDGE_STRENGTH: f32 = 0.4;
pub const SCROLL_EDGE_SIZE: f32 = 22.0;

/// The radius a feature inset by `inset` inside a corner of radius `outer`
/// must take for the two arcs to stay concentric, which is what keeps a nested
/// control from reading as a different shape from the surface holding it.
pub fn concentric(outer: u8, inset: i8) -> u8 {
    outer.saturating_sub(inset.max(0) as u8)
}

/// The radius that makes a control of the supplied height a capsule, which is
/// the shape every pill-shaped control in the appearance takes.
pub fn capsule(height: f32) -> u8 {
    assert!(
        height > 0.0 && height.is_finite(),
        "a capsule is as tall as a positive number of points, not {height}"
    );
    (height / 2.0).round().clamp(0.0, f32::from(u8::MAX)) as u8
}

/// How dark the window currently is: 0 while the light appearance is settled,
/// 1 while the dark one is, and the eased value in between for `THEME_FADE`
/// seconds after the appearance changes. Every colour, tint and rim in the
/// window is read through it, so switching appearance cross-fades the whole
/// window rather than replacing it between two frames.
pub fn appearance(ctx: &egui::Context) -> f32 {
    ctx.animate_bool_with_time(
        egui::Id::new("appearance-fade"),
        ctx.theme() == egui::Theme::Dark,
        THEME_FADE,
    )
}

/// Maps a semantic dark color to the corresponding current appearance color,
/// mixed at the fade's own position while one is running.
pub fn color(ctx: &egui::Context, dark: Color32) -> Color32 {
    mix(light_color(dark), dark, appearance(ctx))
}

/// `a` at 0, `b` at 1, and the linear blend between them, which is what every
/// token crossing an appearance change travels along.
pub fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    if t <= 0.0 {
        return a;
    }
    if t >= 1.0 {
        return b;
    }
    Color32::from(egui::Rgba::from(a) * (1.0 - t) + egui::Rgba::from(b) * t)
}

/// The same blend between two plain quantities -- a tint's coverage, a rim's
/// strength -- so a material crosses the appearance change with its colours.
pub fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t.clamp(0.0, 1.0)
}

/// Maps dark surface and foreground tokens to their light appearance counterparts.
fn light_color(dark: Color32) -> Color32 {
    match dark {
        TEXT_BRIGHT => hex(0x1d1d1f),
        DARK_0 => hex(0x29292b),
        DARK_1 => hex(0x48484a),
        DARK_2 => hex(0x636366),
        DARK_3 => hex(0x8e8e93),
        DARK_4 => hex(0xd1d1d6),
        DARK_5 => Color32::WHITE,
        DARK_6 => hex(0xfafafa),
        DARK_7 => hex(0xf2f2f4),
        DARK_8 => hex(0xe5e5e9),
        GRAY_3 => hex(0x48484a),
        GRAY_5 => hex(0x636366),
        WINDOW_INACTIVE => hex(0xd5d5d7),
        BLUE | BLUE_LIGHT => hex(0x007aff),
        GREEN => hex(0x248a3d),
        YELLOW => hex(0x9c6500),
        RED | RED_PALE => hex(0xd70015),
        TEAL | TEAL_LIGHT | TEAL_PALE => hex(0x007f86),
        _ => dark,
    }
}

/// Installs fonts and both appearance styles, initially following the system appearance.
pub fn apply(ctx: &egui::Context) {
    install_fonts(ctx);

    ctx.set_theme(egui::ThemePreference::System);
    ctx.all_styles_mut(style);
}

/// Applies shared control metrics and the palette selected by the style's theme.
fn style(style: &mut egui::Style) {
    let v = &mut style.visuals;

    v.panel_fill = BODY;
    v.window_fill = SURFACE;
    v.window_stroke = Stroke::new(HAIRLINE, BORDER);
    v.window_corner_radius = CornerRadius::same(GROUP_RADIUS);
    v.menu_corner_radius = CornerRadius::same(GROUP_RADIUS);
    v.window_shadow = PANEL_SHADOW;
    v.popup_shadow = CHROME_SHADOW;
    v.extreme_bg_color = DARK_8;
    v.faint_bg_color = SURFACE;
    v.code_bg_color = DARK_8;
    v.warn_fg_color = YELLOW;
    v.error_fg_color = RED;
    v.hyperlink_color = BLUE_LIGHT;
    v.selection.bg_fill = BLUE;
    v.selection.stroke = Stroke::new(1.0, TEXT_BRIGHT);
    v.weak_text_color = Some(TEXT_DIMMED);
    v.slider_trailing_fill = true;
    v.handle_shape = egui::style::HandleShape::Circle;
    v.button_frame = true;
    v.collapsing_header_frame = false;
    v.indent_has_left_vline = false;
    v.interact_cursor = None;

    let radius = CornerRadius::same(RADIUS);
    let w = &mut v.widgets;
    w.noninteractive.bg_fill = BODY;
    w.noninteractive.weak_bg_fill = BODY;
    w.noninteractive.bg_stroke = Stroke::new(1.0, BORDER);
    w.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
    w.noninteractive.corner_radius = radius;
    w.inactive.bg_fill = DARK_5;
    w.inactive.weak_bg_fill = SURFACE;
    w.inactive.bg_stroke = Stroke::new(1.0, BORDER);
    w.inactive.fg_stroke = Stroke::new(1.0, TEXT);
    w.inactive.corner_radius = radius;
    w.hovered.bg_fill = DARK_4;
    w.hovered.weak_bg_fill = DARK_5;
    w.hovered.bg_stroke = Stroke::new(1.0, DARK_3);
    w.hovered.fg_stroke = Stroke::new(1.0, TEXT_BRIGHT);
    w.hovered.corner_radius = radius;
    w.active.bg_fill = BLUE;
    w.active.weak_bg_fill = DARK_4;
    w.active.bg_stroke = Stroke::new(1.0, BLUE);
    w.active.fg_stroke = Stroke::new(1.0, TEXT_BRIGHT);
    w.active.corner_radius = radius;
    w.open.bg_fill = DARK_5;
    w.open.weak_bg_fill = SURFACE;
    w.open.bg_stroke = Stroke::new(1.0, BORDER);
    w.open.fg_stroke = Stroke::new(1.0, TEXT);
    w.open.corner_radius = radius;

    if !v.dark_mode {
        v.panel_fill = light_color(v.panel_fill);
        v.window_fill = light_color(v.window_fill);
        v.window_stroke.color = light_color(v.window_stroke.color);
        v.extreme_bg_color = light_color(v.extreme_bg_color);
        v.faint_bg_color = light_color(v.faint_bg_color);
        v.code_bg_color = light_color(v.code_bg_color);
        v.weak_text_color = Some(light_color(TEXT_DIMMED));
        v.warn_fg_color = light_color(YELLOW);
        v.error_fg_color = light_color(RED);
        v.hyperlink_color = light_color(BLUE_LIGHT);
        for widget in [
            &mut v.widgets.noninteractive,
            &mut v.widgets.inactive,
            &mut v.widgets.hovered,
            &mut v.widgets.active,
            &mut v.widgets.open,
        ] {
            widget.bg_fill = light_color(widget.bg_fill);
            widget.weak_bg_fill = light_color(widget.weak_bg_fill);
            widget.bg_stroke.color = light_color(widget.bg_stroke.color);
            widget.fg_stroke.color = light_color(widget.fg_stroke.color);
        }
        v.selection.bg_fill = light_color(BLUE);
    }
    v.widgets.active.weak_bg_fill = v.selection.bg_fill;
    v.widgets.active.fg_stroke.color = Color32::WHITE;

    style.text_styles = [
        (TextStyle::Small, FontId::proportional(11.0)),
        (TextStyle::Body, FontId::proportional(FONT_XS)),
        (TextStyle::Button, FontId::proportional(FONT_XS)),
        (TextStyle::Heading, FontId::proportional(FONT_SM)),
        (TextStyle::Monospace, FontId::monospace(11.0)),
    ]
    .into();

    let s = &mut style.spacing;
    s.item_spacing = egui::vec2(8.0, 6.0);
    s.button_padding = egui::vec2(10.0, 3.0);
    s.window_margin = Margin::same(12);
    s.menu_margin = Margin::same(4);
    s.indent = 12.0;
    s.interact_size = egui::vec2(36.0, 22.0);
    s.slider_width = 100.0;
    s.slider_rail_height = 4.0;
    s.combo_width = 140.0;
    s.scroll = egui::style::ScrollStyle {
        bar_width: SCROLLBAR_WIDTH,
        floating_width: SCROLLBAR_WIDTH,
        floating_allocated_width: 0.0,
        handle_min_length: SCROLLBAR_MIN_HANDLE,
        bar_inner_margin: SCROLLBAR_MARGIN,
        bar_outer_margin: SCROLLBAR_MARGIN,
        foreground_color: true,
        dormant_background_opacity: 0.0,
        dormant_handle_opacity: 0.0,
        fade: egui::style::ScrollFadeStyle {
            strength: SCROLL_EDGE_STRENGTH,
            size: SCROLL_EDGE_SIZE,
        },
        ..egui::style::ScrollStyle::floating()
    };
}

/// Registers the window's UI family: a local SF Pro face where the machine carries one, and the
/// bundled Inter everywhere else. The chosen face leads `FontFamily::Proportional`, so egui's own
/// faces stay behind it as fallbacks for the glyphs it does not carry.
fn install_fonts(ctx: &egui::Context) {
    const INTER: &[u8] = include_bytes!("../Inter.ttf");
    let mut fonts = FontDefinitions::default();
    let (face, data) = match local_sf_pro() {
        Some(bytes) => ("SF Pro", FontData::from_owned(bytes)),
        None => {
            assert!(
                is_sfnt(INTER),
                "the bundled Inter face must open with an sfnt version tag"
            );
            ("Inter", FontData::from_static(INTER))
        }
    };
    fonts.font_data.insert(face.to_owned(), data.into());
    fonts
        .families
        .entry(FontFamily::Proportional)
        .or_default()
        .insert(0, face.to_owned());
    assert!(
        fonts.families[&FontFamily::Proportional]
            .first()
            .is_some_and(|first| first.as_str() == face),
        "the proportional family must lead with the {face} face this call registered"
    );
    ctx.set_fonts(fonts);
}

/// Reads the first SF Pro face this machine holds, or `None` where no searched location holds one.
/// The browser has no font directories to search, so the page always renders in the bundled face.
#[cfg(target_arch = "wasm32")]
fn local_sf_pro() -> Option<Vec<u8>> {
    None
}

/// Reads the first SF Pro face this machine holds, taking the searched locations in
/// `sf_pro_paths` order, or `None` where none of them holds one.
#[cfg(not(target_arch = "wasm32"))]
fn local_sf_pro() -> Option<Vec<u8>> {
    sf_pro_paths().into_iter().find_map(|path| read_face(&path))
}

/// The locations a local SF Pro face is looked for in, most specific first: this crate's own
/// untracked copy beside its sources, then the user and system font directories of the platform
/// being built for. Every path is a candidate only -- the caller skips the ones naming no file, and
/// on a machine that never installed the face none of them does.
#[cfg(not(target_arch = "wasm32"))]
fn sf_pro_paths() -> Vec<std::path::PathBuf> {
    let mut paths = vec![std::path::PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/SF-Pro.ttf"
    ))];
    #[cfg(target_os = "windows")]
    {
        if let Some(local) = std::env::var_os("LOCALAPPDATA") {
            paths.push(std::path::Path::new(&local).join("Microsoft/Windows/Fonts/SF-Pro.ttf"));
        }
        if let Some(windows) = std::env::var_os("WINDIR") {
            paths.push(std::path::Path::new(&windows).join("Fonts/SF-Pro.ttf"));
        }
    }
    #[cfg(target_os = "macos")]
    {
        paths.push(std::path::PathBuf::from("/System/Library/Fonts/SFNS.ttf"));
        paths.push(std::path::PathBuf::from("/Library/Fonts/SF-Pro.ttf"));
        if let Some(home) = std::env::var_os("HOME") {
            paths.push(std::path::Path::new(&home).join("Library/Fonts/SF-Pro.ttf"));
        }
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        if let Some(home) = std::env::var_os("HOME") {
            paths.push(std::path::Path::new(&home).join(".local/share/fonts/SF-Pro.ttf"));
        }
        for dir in ["/usr/local/share/fonts", "/usr/share/fonts"] {
            paths.push(std::path::Path::new(dir).join("SF-Pro.ttf"));
        }
    }
    paths
}

/// Reads `path` as an sfnt font file, giving back its bytes, or `None` where the path names
/// nothing readable. A file that is there but is not a face is an error rather than a miss: it is
/// a face the user meant this window to wear, and egui would fault on it two layers from here.
#[cfg(not(target_arch = "wasm32"))]
fn read_face(path: &std::path::Path) -> Option<Vec<u8>> {
    let bytes = std::fs::read(path).ok()?;
    assert!(
        is_sfnt(&bytes),
        "{} must open with an sfnt version tag to be read as a face, found {:?}",
        path.display(),
        &bytes[..bytes.len().min(4)]
    );
    Some(bytes)
}

/// Whether `bytes` open with one of the four sfnt version tags -- TrueType outlines, Apple's
/// legacy `true`, a `ttcf` collection or `OTTO` CFF outlines -- which every face a font directory
/// holds carries and a truncated download or a mislabelled file does not.
fn is_sfnt(bytes: &[u8]) -> bool {
    matches!(
        bytes.first_chunk::<4>(),
        Some(b"\x00\x01\x00\x00" | b"true" | b"ttcf" | b"OTTO")
    )
}
