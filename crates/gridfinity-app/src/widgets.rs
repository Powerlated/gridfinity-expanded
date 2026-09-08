//! Shared Apple-style window controls, form fields, switches, segmented choices,
//! inspector groups and editor drawing helpers. The desktop and browser panels
//! use the same controls, with appearance and dimensions supplied by `theme` and
//! native window gestures included only on desktop.
//!
//! Two kinds of surface are drawn here and the split between them is Apple's:
//! **Liquid Glass does not stack**, so a `material::Glass` layer is reserved for
//! a *sheet* floating over content -- the header, the two panels, the tool
//! cluster over the 3D view, a pop-up menu -- and everything standing on one is
//! a **vibrant fill**, the sheet's own colour lifted, closed by a hairline and
//! lit along its top edge. `reserve` books a paint slot before a container's
//! contents are laid out and `place`/`place_vibrant` fill it once the
//! container's rectangle is known; `vibrant` paints a control whose rectangle
//! was allocated first. A glass sheet needs a GPU source installed on the
//! context; without one -- every headless test -- it falls back to an opaque
//! rounded fill of its own tint, so every control is drawable, hit-testable and
//! testable with no preview behind it.

use eframe::egui::{self, Color32, CornerRadius, Frame, Margin, Pos2, Response, RichText, Stroke};

use crate::{icons, material, squircle, theme};

/// The whole of one glass surface as a single shape: its drop shadow and then
/// the surface, or an opaque rounded fill of the same tint and radius where no
/// preview is installed on `ctx`.
pub fn glass_shape(ctx: &egui::Context, rect: egui::Rect, glass: material::Glass) -> egui::Shape {
    let radius = CornerRadius::same(glass.radius);
    let mut shapes = Vec::new();
    if glass.shadow.blur > 0 || glass.shadow.spread > 0 {
        shapes.push(egui::Shape::from(glass.shadow.as_shape(rect, radius)));
    }
    shapes.push(
        material::layer(ctx, rect, glass).unwrap_or_else(|| {
            squircle::shape(rect, f32::from(glass.radius), glass.tint, Stroke::NONE)
        }),
    );
    egui::Shape::Vec(shapes)
}

/// Books the paint slot a container's surface goes in, before its contents are
/// laid out, so everything drawn inside lands over it.
pub fn reserve(ui: &egui::Ui) -> egui::layers::ShapeIdx {
    ui.painter().add(egui::Shape::Noop)
}

/// Fills a booked slot once the container's rectangle is known.
pub fn place(
    ui: &egui::Ui,
    slot: egui::layers::ShapeIdx,
    rect: egui::Rect,
    glass: material::Glass,
) {
    ui.painter().set(slot, glass_shape(ui.ctx(), rect, glass));
}

/// Paints a vibrant fill over `rect`: the surface's own colour lifted out of the
/// sheet behind it, closed by a hairline and lit by a specular line along its
/// top edge. This is what a control standing on a glass sheet is made of --
/// Liquid Glass does not stack, so only a sheet floating over content is glass.
fn vibrant_shape(ctx: &egui::Context, rect: egui::Rect, radius: u8, fill: Color32) -> egui::Shape {
    let lip = f32::from(radius) * theme::SQUIRCLE_EXTENT;
    egui::Shape::Vec(vec![
        squircle::shape(
            rect,
            f32::from(radius),
            fill,
            Stroke::new(
                theme::HAIRLINE,
                theme::color(ctx, theme::BORDER).gamma_multiply(theme::VIBRANT_BORDER),
            ),
        ),
        egui::Shape::line_segment(
            [
                egui::pos2(rect.left() + lip, rect.top() + theme::HAIRLINE),
                egui::pos2(rect.right() - lip, rect.top() + theme::HAIRLINE),
            ],
            Stroke::new(theme::HAIRLINE, theme::VIBRANT_EDGE),
        ),
    ])
}

/// That fill, painted immediately.
fn vibrant(ui: &egui::Ui, rect: egui::Rect, radius: u8, fill: Color32) {
    ui.painter().add(vibrant_shape(ui.ctx(), rect, radius, fill));
}

/// That fill into a slot booked before a container's contents were laid out.
pub fn place_vibrant(
    ui: &egui::Ui,
    slot: egui::layers::ShapeIdx,
    rect: egui::Rect,
    radius: u8,
    coverage: f32,
) {
    let fill = theme::color(ui.ctx(), theme::DARK_5).gamma_multiply(coverage);
    ui.painter()
        .set(slot, vibrant_shape(ui.ctx(), rect, radius, fill));
}

/// The coverage a control's fill takes from its response: heavier under the
/// pointer, heavier still while it is held.
fn control_fill(ui: &egui::Ui, response: &Response) -> Color32 {
    let coverage = if response.is_pointer_button_down_on() {
        theme::VIBRANT_PRESSED
    } else if response.hovered() {
        theme::VIBRANT_HOVER
    } else {
        theme::VIBRANT_FILL
    };
    theme::color(ui.ctx(), theme::DARK_5).gamma_multiply(coverage)
}

/// The fill of a control carrying the current choice, which is the accent at the
/// same coverages rather than the sheet's own colour.
fn selected_fill(response: &Response, accent: Color32) -> Color32 {
    let coverage = if response.hovered() {
        1.0
    } else {
        theme::VIBRANT_PRESSED
    };
    accent.gamma_multiply(coverage)
}

/// The fill of a well or a track, which reads as cut into the sheet.
fn recessed_fill(ui: &egui::Ui) -> Color32 {
    theme::color(ui.ctx(), theme::DARK_8).gamma_multiply(theme::VIBRANT_RECESS)
}

/// The accent halo a keyboard-focused control stands in, drawn outside its own
/// rim so the control's shape is unchanged by focus.
fn focus_ring(ui: &egui::Ui, response: &Response, rect: egui::Rect, radius: u8) {
    if !response.has_focus() {
        return;
    }
    ui.painter().add(squircle::stroked(
        rect.expand(theme::FOCUS_WIDTH),
        f32::from(radius) + theme::FOCUS_WIDTH,
        Stroke::new(theme::FOCUS_WIDTH, theme::color(ui.ctx(), theme::BLUE)),
    ));
}

/// The ink a control's label takes: the panel's own for an ordinary control and
/// white on the accent for one carrying the current choice.
fn control_ink(ui: &egui::Ui, selected: bool) -> Color32 {
    if selected {
        Color32::WHITE
    } else {
        theme::color(ui.ctx(), theme::TEXT)
    }
}

/// Returns a square glass toolbar action carrying `icon` alone, named `text` to
/// the accessibility tree and in its tooltip.
pub fn toolbar_button(ui: &mut egui::Ui, icon: icons::Icon, text: &str) -> Response {
    let size = egui::Vec2::splat(theme::TOOLBAR_CONTROL_HEIGHT);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    response
        .widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), text));
    let radius = theme::capsule(size.y);
    vibrant(ui, rect, radius, control_fill(ui, &response));
    icons::paint(ui, rect, icon);
    focus_ring(ui, &response, rect, radius);
    response.on_hover_text(text)
}

/// The same control carrying a state rather than an action: its capsule takes
/// the accent while `on`, which is how a toolbar toggle reads as pressed in.
pub fn toggle_button(ui: &mut egui::Ui, icon: icons::Icon, text: &str, on: bool) -> Response {
    let size = egui::Vec2::splat(theme::TOOLBAR_CONTROL_HEIGHT);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    response
        .widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Button, ui.is_enabled(), on, text));
    let fill = if on {
        selected_fill(&response, theme::color(ui.ctx(), theme::BLUE))
    } else {
        control_fill(ui, &response)
    };
    let radius = theme::capsule(size.y);
    vibrant(ui, rect, radius, fill);
    icons::paint_in(ui, rect, icon, control_ink(ui, on));
    focus_ring(ui, &response, rect, radius);
    response.on_hover_text(text)
}

/// Returns a glass push button carrying `text`, and `icon` before it when one is
/// supplied. The capsule is as wide as its content and as tall as every other
/// control, so a row of them shares one baseline.
pub fn push_button(ui: &mut egui::Ui, icon: Option<icons::Icon>, text: &str) -> Response {
    let font = egui::TextStyle::Button.resolve(ui.style());
    let ink = control_ink(ui, false);
    let galley = ui
        .painter()
        .layout_no_wrap(text.to_owned(), font, ink);
    let lead = icon.map_or(0.0, |_| theme::ICON_SIZE + theme::CONTROL_ICON_GAP);
    let size = egui::vec2(
        galley.size().x + lead + 2.0 * theme::CONTROL_PADDING_X,
        theme::CONTROL_HEIGHT,
    );
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    response
        .widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), text));
    let radius = theme::capsule(size.y);
    vibrant(ui, rect, radius, control_fill(ui, &response));
    if let Some(icon) = icon {
        let box_rect = egui::Rect::from_center_size(
            egui::pos2(
                rect.left() + theme::CONTROL_PADDING_X + theme::ICON_SIZE / 2.0,
                rect.center().y,
            ),
            egui::Vec2::splat(theme::ICON_SIZE),
        );
        icons::paint_in(ui, box_rect, icon, ink);
    }
    ui.painter().galley(
        egui::pos2(
            rect.left() + theme::CONTROL_PADDING_X + lead,
            rect.center().y - galley.size().y / 2.0,
        ),
        galley,
        ink,
    );
    focus_ring(ui, &response, rect, radius);
    response
}

/// Returns a small square control carrying `icon` alone, for a row's own
/// action rather than the window's -- the control that deletes a wall or a cut.
pub fn icon_button(ui: &mut egui::Ui, icon: icons::Icon, text: &str) -> Response {
    let size = egui::Vec2::splat(theme::CONTROL_HEIGHT - theme::SEGMENT_INSET as f32 * 2.0);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    response
        .widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), text));
    let radius = theme::capsule(size.y);
    vibrant(ui, rect, radius, control_fill(ui, &response));
    icons::paint(ui, rect, icon);
    focus_ring(ui, &response, rect, radius);
    response.on_hover_text(text)
}

/// Maps the toolbar background to native window dragging and double-click zoom.
#[cfg(not(target_arch = "wasm32"))]
pub fn window_drag(ui: &mut egui::Ui) {
    let response = ui.interact(
        ui.max_rect(),
        ui.id().with("window-drag"),
        egui::Sense::click_and_drag(),
    );
    if response.drag_started() {
        ui.ctx().send_viewport_cmd(egui::ViewportCommand::StartDrag);
    }
    if response.double_clicked() {
        let maximized = ui.input(|i| i.viewport().maximized.unwrap_or(false));
        ui.ctx()
            .send_viewport_cmd(egui::ViewportCommand::Maximized(!maximized));
    }
}

/// Maps the three leading toolbar buttons to close, minimize and zoom commands.
///
/// The glyphs are revealed by the pointer being anywhere over the group rather
/// than over one button, which is how the real controls behave, and each takes
/// its own dark tint of the fill it sits in. A window that is not the focused
/// one shows three grey discs and no glyph at all.
#[cfg(not(target_arch = "wasm32"))]
pub fn window_controls(ui: &mut egui::Ui) {
    let focused = ui.input(|i| i.viewport().focused.unwrap_or(true));
    let group = ui.id().with("window-controls");
    let lit = focused
        && ui
            .ctx()
            .data(|data| data.get_temp::<bool>(group))
            .unwrap_or(false);
    let mut over = false;
    for (index, (fill, glyph, name)) in [
        (theme::WINDOW_CLOSE, theme::WINDOW_CLOSE_GLYPH, "Close window"),
        (
            theme::WINDOW_MINIMIZE,
            theme::WINDOW_MINIMIZE_GLYPH,
            "Minimize window",
        ),
        (theme::WINDOW_ZOOM, theme::WINDOW_ZOOM_GLYPH, "Zoom window"),
    ]
    .into_iter()
    .enumerate()
    {
        let (rect, response) =
            ui.allocate_exact_size(theme::WINDOW_CONTROL_SIZE, egui::Sense::click());
        response.widget_info(|| {
            egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), name)
        });
        over |= response.hovered();
        let center = rect.center();
        ui.painter().circle(
            center,
            theme::WINDOW_CONTROL_RADIUS,
            if focused { fill } else { theme::WINDOW_INACTIVE },
            Stroke::new(theme::HAIRLINE, theme::SLIDER_EDGE),
        );
        if lit || response.has_focus() {
            let d = theme::WINDOW_GLYPH_RADIUS;
            let stroke = Stroke::new(1.0, glyph);
            match index {
                0 => {
                    ui.painter().line_segment(
                        [center - egui::vec2(d, d), center + egui::vec2(d, d)],
                        stroke,
                    );
                    ui.painter().line_segment(
                        [center - egui::vec2(d, -d), center + egui::vec2(d, -d)],
                        stroke,
                    );
                }
                1 => {
                    ui.painter().line_segment(
                        [center - egui::vec2(d, 0.0), center + egui::vec2(d, 0.0)],
                        stroke,
                    );
                }
                _ => {
                    for corner in [-1.0_f32, 1.0] {
                        ui.painter().add(egui::Shape::convex_polygon(
                            vec![
                                center + egui::vec2(-d * corner, -d * corner),
                                center + egui::vec2(d * corner, -d * corner),
                                center + egui::vec2(-d * corner, d * corner),
                            ],
                            glyph,
                            Stroke::NONE,
                        ));
                    }
                }
            }
        }
        if response.clicked() {
            ui.ctx().send_viewport_cmd(match index {
                0 => egui::ViewportCommand::Close,
                1 => egui::ViewportCommand::Minimized(true),
                _ => egui::ViewportCommand::Maximized(
                    !ui.input(|i| i.viewport().maximized.unwrap_or(false)),
                ),
            });
        }
        response.on_hover_text(name);
    }
    ui.ctx().data_mut(|data| data.insert_temp(group, over));
    ui.add_space(ui.spacing().item_spacing.x);
}

/// Maps the undecorated window's four edges and corners to native resize gestures.
#[cfg(not(target_arch = "wasm32"))]
pub fn window_resize(ui: &mut egui::Ui) {
    if ui.input(|i| i.viewport().maximized.unwrap_or(false)) {
        return;
    }
    let rect = ui.ctx().content_rect();
    let edge = theme::WINDOW_EDGE;
    let Some(pointer) = ui.input(|i| i.pointer.hover_pos()) else {
        return;
    };
    let left = pointer.x < rect.left() + edge;
    let right = pointer.x > rect.right() - edge;
    let top = pointer.y < rect.top() + edge;
    let bottom = pointer.y > rect.bottom() - edge;
    use egui::{CursorIcon, ResizeDirection};
    let (direction, cursor) = match (left, right, top, bottom) {
        (true, _, true, _) => (ResizeDirection::NorthWest, CursorIcon::ResizeNwSe),
        (true, _, _, true) => (ResizeDirection::SouthWest, CursorIcon::ResizeNeSw),
        (_, true, true, _) => (ResizeDirection::NorthEast, CursorIcon::ResizeNeSw),
        (_, true, _, true) => (ResizeDirection::SouthEast, CursorIcon::ResizeNwSe),
        (true, _, _, _) => (ResizeDirection::West, CursorIcon::ResizeHorizontal),
        (_, true, _, _) => (ResizeDirection::East, CursorIcon::ResizeHorizontal),
        (_, _, true, _) => (ResizeDirection::North, CursorIcon::ResizeVertical),
        (_, _, _, true) => (ResizeDirection::South, CursorIcon::ResizeVertical),
        _ => return,
    };
    ui.ctx().set_cursor_icon(cursor);
    if ui.input(|i| i.pointer.primary_pressed()) {
        ui.ctx()
            .send_viewport_cmd(egui::ViewportCommand::BeginResize(direction));
    }
}

/// A field name in its supplied case, using the shared control text size.
pub fn label_text(ui: &egui::Ui, text: &str) -> RichText {
    RichText::new(text)
        .size(theme::FONT_XS)
        .color(theme::color(ui.ctx(), theme::TEXT))
}

/// That label, written into `ui`.
pub fn label(ui: &mut egui::Ui, text: &str) {
    ui.label(label_text(ui, text));
}

/// Maps a labeled boolean to a full-width switch row, returning a keyboard-focusable
/// response whose changed flag records a toggle and whose metadata exposes its state.
pub fn switch(ui: &mut egui::Ui, value: &mut bool, text: impl Into<String>) -> Response {
    let text = text.into();
    let font = egui::TextStyle::Body.resolve(ui.style());
    let ink = theme::color(ui.ctx(), theme::TEXT);
    let gap = ui.spacing().item_spacing.x;
    let label_width = (ui.available_width() - theme::SWITCH_SIZE.x - gap).max(0.0);
    let galley = ui.painter().layout(text.clone(), font, ink, label_width);
    let height = theme::SWITCH_ROW_HEIGHT.max(galley.size().y);
    let (rect, mut response) = ui.allocate_exact_size(
        egui::vec2(ui.available_width(), height),
        egui::Sense::click(),
    );
    if response.clicked() {
        *value = !*value;
        response.mark_changed();
    }
    response.widget_info(|| {
        egui::WidgetInfo::selected(egui::WidgetType::Checkbox, ui.is_enabled(), *value, &text)
    });
    let animation = ui
        .ctx()
        .animate_bool_with_time(response.id, *value, theme::SWITCH_DURATION);
    let track = egui::Rect::from_center_size(
        egui::pos2(rect.right() - theme::SWITCH_SIZE.x / 2.0, rect.center().y),
        theme::SWITCH_SIZE,
    );
    let off = theme::color(ui.ctx(), theme::BORDER);
    let fill = egui::Color32::from(
        egui::Rgba::from(off) * (1.0 - animation) + egui::Rgba::from(theme::SWITCH_ON) * animation,
    );
    ui.painter().add(squircle::shape(
        track,
        track.height() / 2.0,
        fill,
        Stroke::NONE,
    ));
    if response.has_focus() {
        ui.painter().add(squircle::stroked(
            track.expand(theme::FOCUS_WIDTH),
            track.height() / 2.0 + theme::FOCUS_WIDTH,
            Stroke::new(theme::FOCUS_WIDTH, theme::color(ui.ctx(), theme::BLUE)),
        ));
    }
    let radius = track.height() / 2.0 - theme::SWITCH_INSET;
    let x = egui::lerp(
        (track.left() + track.height() / 2.0)..=(track.right() - track.height() / 2.0),
        animation,
    );
    ui.painter().circle_filled(
        egui::pos2(x, track.center().y) + theme::SLIDER_SHADOW_OFFSET,
        radius,
        theme::SLIDER_SHADOW,
    );
    ui.painter().circle(
        egui::pos2(x, track.center().y),
        radius,
        Color32::WHITE,
        Stroke::new(theme::HAIRLINE, theme::SLIDER_EDGE),
    );
    ui.painter().galley(
        egui::pos2(rect.left(), rect.center().y - galley.size().y / 2.0),
        galley,
        ink,
    );
    response
}

/// Muted helper copy under a control, as `Field.tsx`'s `Hint`. Wraps, because
/// every hint in the web app is a sentence rather than a phrase.
pub fn hint(ui: &mut egui::Ui, text: &str) {
    ui.label(
        RichText::new(text)
            .size(11.0)
            .color(theme::color(ui.ctx(), theme::TEXT_DIMMED)),
    );
}

/// A value the eye should land on: `<Text c="bright">`.
pub fn value_text(ui: &egui::Ui, text: &str) -> RichText {
    RichText::new(text)
        .size(theme::FONT_SM)
        .color(theme::color(ui.ctx(), theme::TEXT_BRIGHT))
}

/// A numeric field with its name and right-aligned value above a full-width
/// slider, followed by optional helper text. Values and units share a line
/// without reducing the slider's usable drag distance.
///
/// Returns whether the drag changed the value, so a caller accumulates
/// `changed |= slider_field(..)` exactly as it accumulates a bare `Slider`.
pub fn slider_field<T: egui::emath::Numeric>(
    ui: &mut egui::Ui,
    name: &str,
    value: &mut T,
    range: std::ops::RangeInclusive<T>,
    display: impl Fn(&T) -> String,
    unit: &str,
    hint_text: Option<&str>,
) -> bool {
    let mut changed = false;
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 4.0;
        ui.horizontal_wrapped(|ui| {
            label(ui, name);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if !unit.is_empty() {
                    ui.label(RichText::new(unit).color(theme::color(ui.ctx(), theme::TEXT_DIMMED)));
                }
                ui.label(value_text(ui, &display(value)));
            });
        });
        ui.spacing_mut().slider_width = ui.available_width();
        let minimum = range.start().to_f64();
        let maximum = range.end().to_f64();
        let response = ui
            .scope(|ui| {
                ui.spacing_mut().interact_size.y = theme::SLIDER_HEIGHT;
                ui.set_opacity(0.0);
                ui.add(egui::Slider::new(value, range).show_value(false))
            })
            .inner;
        changed = response.changed();
        let radius = response.rect.height() / theme::SLIDER_RADIUS_RATIO;
        let rail = response.rect.shrink2(egui::vec2(
            radius,
            (response.rect.height() - ui.spacing().slider_rail_height) / 2.0,
        ));
        let fraction = if maximum > minimum {
            ((value.to_f64() - minimum) / (maximum - minimum)) as f32
        } else {
            0.0
        };
        let center = egui::pos2(egui::lerp(rail.x_range(), fraction), rail.center().y);
        let accent = theme::color(ui.ctx(), theme::BLUE);
        ui.painter().add(squircle::shape(
            rail,
            rail.height() / 2.0,
            theme::color(ui.ctx(), theme::BORDER),
            Stroke::NONE,
        ));
        ui.painter().add(squircle::shape(
            egui::Rect::from_min_max(rail.min, egui::pos2(center.x, rail.bottom())),
            rail.height() / 2.0,
            accent,
            Stroke::NONE,
        ));
        ui.painter().circle_filled(
            center + theme::SLIDER_SHADOW_OFFSET,
            radius,
            theme::SLIDER_SHADOW,
        );
        ui.painter().circle(
            center,
            radius,
            Color32::WHITE,
            Stroke::new(theme::HAIRLINE, theme::SLIDER_EDGE),
        );
        if response.has_focus() {
            ui.painter().circle_stroke(
                center,
                radius + theme::FOCUS_WIDTH,
                Stroke::new(theme::FOCUS_WIDTH, accent),
            );
        }
        if let Some(text) = hint_text {
            hint(ui, text);
        }
    });
    changed
}

/// A number typed or dragged in its own glass well, `width` logical pixels wide
/// and stepping by `speed` per pixel of drag. Returns the drag's response, so a
/// caller accumulates `changed |= number_field(..).changed()`.
pub fn number_field<T: egui::emath::Numeric>(
    ui: &mut egui::Ui,
    value: &mut T,
    range: std::ops::RangeInclusive<T>,
    speed: f64,
    suffix: &str,
    width: f32,
) -> Response {
    assert!(
        width > 0.0,
        "a number field is drawn at a positive width, not {width}"
    );
    let slot = reserve(ui);
    let response = ui
        .scope(|ui| {
            ui.visuals_mut().button_frame = false;
            ui.spacing_mut().interact_size.y = theme::CONTROL_HEIGHT;
            ui.add_sized(
                egui::vec2(width, theme::CONTROL_HEIGHT),
                egui::DragValue::new(value)
                    .range(range)
                    .speed(speed)
                    .suffix(suffix),
            )
        })
        .inner;
    let radius = theme::capsule(response.rect.height());
    let well = response.rect;
    ui.painter().set(
        slot,
        squircle::shape(
            well,
            f32::from(radius),
            recessed_fill(ui),
            Stroke::new(
                theme::HAIRLINE,
                theme::color(ui.ctx(), theme::BORDER).gamma_multiply(theme::VIBRANT_BORDER),
            ),
        ),
    );
    focus_ring(ui, &response, well, radius);
    response
}

/// A macOS pop-up button: the current choice in a glass capsule with the
/// up/down chevron pair, opening a glass menu of `options` beneath it. Returns
/// the option chosen this frame and `None` on every other frame.
pub fn popup_button<T: Clone>(
    ui: &mut egui::Ui,
    salt: &str,
    selected: &str,
    options: &[(T, &str)],
) -> Option<T> {
    let font = egui::TextStyle::Button.resolve(ui.style());
    let ink = control_ink(ui, false);
    let width = ui.available_width();
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(width, theme::CONTROL_HEIGHT),
        egui::Sense::click(),
    );
    let response = response.on_hover_cursor(egui::CursorIcon::PointingHand);
    response.widget_info(|| {
        egui::WidgetInfo::labeled(egui::WidgetType::ComboBox, ui.is_enabled(), selected)
    });
    let radius = theme::capsule(rect.height());
    vibrant(ui, rect, radius, control_fill(ui, &response));
    let galley = ui.painter().layout_no_wrap(selected.to_owned(), font, ink);
    ui.painter().galley(
        egui::pos2(
            rect.left() + theme::CONTROL_PADDING_X,
            rect.center().y - galley.size().y / 2.0,
        ),
        galley,
        ink,
    );
    icons::paint_in(
        ui,
        egui::Rect::from_center_size(
            egui::pos2(
                rect.right() - theme::CONTROL_PADDING_X - theme::ICON_SIZE / 2.0,
                rect.center().y,
            ),
            egui::Vec2::splat(theme::ICON_SIZE),
        ),
        icons::Icon::ChevronUpDown,
        theme::color(ui.ctx(), theme::TEXT_DIMMED),
    );
    focus_ring(ui, &response, rect, radius);

    let mut picked = None;
    egui::Popup::menu(&response)
        .id(ui.make_persistent_id(salt))
        .width(width.max(rect.width()))
        .frame(Frame::new().inner_margin(Margin::same(theme::SEGMENT_INSET)))
        .show(|ui| {
            let slot = reserve(ui);
            for (value, text) in options {
                if menu_row(ui, text, *text == selected).clicked() {
                    picked = Some(value.clone());
                    ui.close();
                }
            }
            let rect = ui
                .min_rect()
                .expand(f32::from(theme::SEGMENT_INSET));
            place(ui, slot, rect, material::Glass::chrome(ui.ctx()).with_radius(theme::GROUP_RADIUS));
        });
    picked
}

/// One row of a pop-up menu: full width, its label at the capsule's own inset,
/// filled with the accent while the pointer is over it or it is the current
/// choice. Returns the row's click response.
fn menu_row(ui: &mut egui::Ui, text: &str, selected: bool) -> Response {
    let font = egui::TextStyle::Button.resolve(ui.style());
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(ui.available_width(), theme::CONTROL_HEIGHT),
        egui::Sense::click(),
    );
    response.widget_info(|| {
        egui::WidgetInfo::selected(egui::WidgetType::Button, ui.is_enabled(), selected, text)
    });
    let highlighted = response.hovered() || selected;
    if highlighted {
        ui.painter().add(squircle::shape(
            rect,
            f32::from(theme::concentric(theme::GROUP_RADIUS, theme::SEGMENT_INSET)),
            theme::color(ui.ctx(), theme::BLUE),
            Stroke::NONE,
        ));
    }
    let ink = control_ink(ui, highlighted);
    let galley = ui.painter().layout_no_wrap(text.to_owned(), font, ink);
    ui.painter().galley(
        egui::pos2(
            rect.left() + theme::CONTROL_PADDING_X,
            rect.center().y - galley.size().y / 2.0,
        ),
        galley,
        ink,
    );
    response
}

/// `StatusBanner`: a green tick when `ok`, an amber warning when not, with the
/// message beside it in a tinted frame.
///
/// The tint is the state colour at low alpha over the panel's own ground, which
/// is what Mantine's `variant="light"` Alert paints.
pub fn status_banner(ui: &mut egui::Ui, ok: bool, text: &str) {
    let color = if ok {
        theme::color(ui.ctx(), theme::GREEN)
    } else {
        theme::color(ui.ctx(), theme::YELLOW)
    };
    Frame::new()
        .fill(color.gamma_multiply(0.14))
        .stroke(Stroke::new(theme::HAIRLINE, color.gamma_multiply(0.5)))
        .corner_radius(CornerRadius::same(theme::GROUP_RADIUS))
        .inner_margin(Margin::symmetric(8, 6))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                ui.label(RichText::new(if ok { "✓" } else { "⚠" }).color(color));
                ui.label(RichText::new(text).color(theme::color(ui.ctx(), theme::TEXT)));
            });
        });
}

/// One section of the settings accordion: a glass group holding a semibold name,
/// a disclosure chevron at its trailing edge, and `body` when it is open.
pub fn section<R>(
    ui: &mut egui::Ui,
    name: &str,
    default_open: bool,
    body: impl FnOnce(&mut egui::Ui) -> R,
) -> Option<R> {
    let slot = reserve(ui);
    let out = Frame::new()
        .inner_margin(Margin::same(theme::GROUP_MARGIN))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            let id = ui.make_persistent_id(name);
            let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(
                ui.ctx(),
                id,
                default_open,
            );
            let header = ui
                .horizontal(|ui| {
                    let (rect, response) = ui.allocate_exact_size(
                        egui::vec2(ui.available_width(), theme::CONTROL_HEIGHT),
                        egui::Sense::click(),
                    );
                    response.widget_info(|| {
                        egui::WidgetInfo::labeled(
                            egui::WidgetType::CollapsingHeader,
                            ui.is_enabled(),
                            name,
                        )
                    });
                    let ink = theme::color(ui.ctx(), theme::TEXT);
                    let font = egui::TextStyle::Heading.resolve(ui.style());
                    let galley = ui.painter().layout_no_wrap(name.to_owned(), font, ink);
                    ui.painter().galley(
                        egui::pos2(rect.left(), rect.center().y - galley.size().y / 2.0),
                        galley,
                        ink,
                    );
                    icons::paint_in(
                        ui,
                        egui::Rect::from_center_size(
                            egui::pos2(rect.right() - theme::ICON_SIZE / 2.0, rect.center().y),
                            egui::Vec2::splat(theme::ICON_SIZE),
                        ),
                        if state.is_open() {
                            icons::Icon::ChevronDown
                        } else {
                            icons::Icon::Collapse
                        },
                        theme::color(ui.ctx(), theme::TEXT_DIMMED),
                    );
                    response
                })
                .inner;
            if header.clicked() {
                state.toggle(ui);
            }
            let out = state
                .show_body_unindented(ui, |ui| {
                    ui.add_space(2.0);
                    let out = body(ui);
                    ui.add_space(4.0);
                    out
                })
                .map(|inner| inner.inner);
            state.store(ui.ctx());
            out
        });
    place_vibrant(
        ui,
        slot,
        out.response.rect,
        theme::GROUP_RADIUS,
        theme::VIBRANT_FILL,
    );
    ui.add_space(theme::GROUP_GAP);
    out.inner
}

/// A bin button: the bin's own colour as a dot, then its name, on a glass
/// capsule tinted with that colour while it is the active bin. The counterpart
/// of `ShapeTab`'s bin buttons and their `leftSection` swatch.
pub fn swatch_button(ui: &mut egui::Ui, selected: bool, color: Color32, text: &str) -> Response {
    const DOT_R: f32 = 4.0;
    let font = egui::TextStyle::Button.resolve(ui.style());
    let ink = control_ink(ui, selected);
    let galley = ui.painter().layout_no_wrap(text.to_owned(), font, ink);
    let lead = 3.0 * DOT_R + theme::CONTROL_PADDING_X;
    let size = egui::vec2(
        galley.size().x + lead + theme::CONTROL_PADDING_X,
        theme::CONTROL_HEIGHT,
    );
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    response.widget_info(|| {
        egui::WidgetInfo::selected(egui::WidgetType::Button, ui.is_enabled(), selected, text)
    });
    let radius = theme::capsule(size.y);
    let fill = if selected {
        selected_fill(&response, color)
    } else {
        control_fill(ui, &response)
    };
    vibrant(ui, rect, radius, fill);
    ui.painter().circle_filled(
        Pos2::new(rect.left() + theme::CONTROL_PADDING_X + DOT_R, rect.center().y),
        DOT_R,
        if selected { Color32::WHITE } else { color },
    );
    ui.painter().galley(
        Pos2::new(rect.left() + lead, rect.center().y - galley.size().y / 2.0),
        galley,
        ink,
    );
    focus_ring(ui, &response, rect, radius);
    response
}

/// A segmented row of mutually exclusive choices, as macOS's own: a recessed
/// glass track with one raised glass cell carrying the current choice. Cells are
/// equal width, filling `ui` when `full_width` and sized to their widest label
/// when not.
///
/// Returns the row's response, whose changed flag is set exactly when this
/// frame's input moved `current`, so a caller accumulates
/// `changed |= segmented(..).changed()`. The whole row takes
/// one focus stop and the arrow keys move the choice within it, which is how a
/// segmented control behaves and what a row of separate buttons cannot do.
pub fn segmented<T: PartialEq + Copy>(
    ui: &mut egui::Ui,
    current: &mut T,
    options: &[(T, &str)],
    full_width: bool,
) -> Response {
    assert!(
        !options.is_empty(),
        "a segmented control offers at least one choice"
    );
    let font = egui::TextStyle::Button.resolve(ui.style());
    let ink = theme::color(ui.ctx(), theme::TEXT);
    let inset = f32::from(theme::SEGMENT_INSET);
    let count = options.len() as f32;
    let galleys: Vec<_> = options
        .iter()
        .map(|(_, text)| {
            ui.painter()
                .layout_no_wrap((*text).to_owned(), font.clone(), ink)
        })
        .collect();
    let widest = galleys
        .iter()
        .map(|galley| galley.size().x)
        .fold(0.0_f32, f32::max);
    let cell = if full_width {
        ((ui.available_width() - 2.0 * inset) / count).max(0.0)
    } else {
        widest + 2.0 * theme::CONTROL_PADDING_X
    };
    let size = egui::vec2(
        cell * count + 2.0 * inset,
        theme::CONTROL_HEIGHT + 2.0 * inset,
    );
    let (rect, mut response) = ui.allocate_exact_size(size, egui::Sense::click());
    let chosen = options.iter().position(|(value, _)| value == current);

    let mut changed = false;
    let choose = |index: usize, current: &mut T, changed: &mut bool| {
        if options[index].0 != *current {
            *current = options[index].0;
            *changed = true;
        }
    };
    if let (true, Some(pointer)) = (response.clicked(), response.interact_pointer_pos()) {
        let index = (((pointer.x - rect.left() - inset) / cell.max(1.0)) as usize)
            .min(options.len() - 1);
        choose(index, current, &mut changed);
    }
    if response.has_focus() {
        let step = ui.input(|i| {
            i32::from(i.key_pressed(egui::Key::ArrowRight))
                - i32::from(i.key_pressed(egui::Key::ArrowLeft))
        });
        if step != 0 && let Some(at) = chosen {
            let index = (at as i32 + step).clamp(0, options.len() as i32 - 1) as usize;
            choose(index, current, &mut changed);
        }
    }
    if changed {
        response.mark_changed();
    }
    let names = options.iter().map(|(_, text)| *text).collect::<Vec<_>>();
    response.widget_info(|| {
        egui::WidgetInfo::selected(
            egui::WidgetType::RadioGroup,
            ui.is_enabled(),
            true,
            names.join(", "),
        )
    });

    let cell_radius = theme::capsule(theme::CONTROL_HEIGHT);
    let track_radius = cell_radius.saturating_add(theme::SEGMENT_INSET as u8);
    ui.painter().add(squircle::shape(
        rect,
        f32::from(track_radius),
        recessed_fill(ui),
        Stroke::NONE,
    ));
    let hovered = response.hover_pos().and_then(|pointer| {
        rect.contains(pointer).then(|| {
            (((pointer.x - rect.left() - inset) / cell.max(1.0)) as usize).min(options.len() - 1)
        })
    });
    for (index, galley) in galleys.into_iter().enumerate() {
        let selected = chosen == Some(index);
        let cell_rect = egui::Rect::from_min_size(
            egui::pos2(rect.left() + inset + cell * index as f32, rect.top() + inset),
            egui::vec2(cell, theme::CONTROL_HEIGHT),
        );
        if selected {
            vibrant(
                ui,
                cell_rect,
                cell_radius,
                theme::color(ui.ctx(), theme::DARK_5)
                    .gamma_multiply(if hovered == Some(index) {
                        theme::VIBRANT_PRESSED
                    } else {
                        theme::VIBRANT_HOVER
                    }),
            );
        } else if hovered == Some(index) {
            ui.painter().add(squircle::shape(
                cell_rect,
                f32::from(cell_radius),
                theme::color(ui.ctx(), theme::DARK_5).gamma_multiply(theme::VIBRANT_RECESS),
                Stroke::NONE,
            ));
        }
        let ink = control_ink(ui, false);
        ui.painter()
            .galley(cell_rect.center() - galley.size() / 2.0, galley, ink);
    }
    focus_ring(ui, &response, rect, track_radius);
    response
}

/// A line drawn in `on`-long dashes separated by `off`-long gaps, which is
/// `stroke-dasharray` and the one thing `editor.css` expresses that egui's
/// painter does not: an opening and a candidate cut are both dashed there, and
/// solid they would read as a wall.
pub fn dashed_line(painter: &egui::Painter, points: [Pos2; 2], stroke: Stroke, on: f32, off: f32) {
    assert!(
        on > 0.0 && off > 0.0,
        "a dash pattern advances, but {on} on / {off} off does not"
    );
    let [a, b] = points;
    let span = b - a;
    let length = span.length();
    if length <= f32::EPSILON {
        return;
    }
    let step = span / length;
    let mut travelled = 0.0;
    while travelled < length {
        let end = (travelled + on).min(length);
        painter.line_segment([a + step * travelled, a + step * end], stroke);
        travelled = end + off;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs one input frame through a fixed-size inspector using the production theme.
    fn frame(
        ctx: &egui::Context,
        events: Vec<egui::Event>,
        mut body: impl FnMut(&mut egui::Ui),
    ) -> egui::FullOutput {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                Pos2::ZERO,
                egui::vec2(320.0, 400.0),
            )),
            events,
            ..Default::default()
        };
        ctx.run_ui(input, |ui| {
            body(ui);
        })
    }

    /// Produces a primary pointer press or release at the supplied logical position.
    fn pointer(pos: Pos2, pressed: bool) -> Vec<egui::Event> {
        vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            },
        ]
    }

    /// Presses and releases at one position across two frames, which is what an
    /// egui click is, and returns whatever the caller accumulated.
    fn click(ctx: &egui::Context, pos: Pos2, mut body: impl FnMut(&mut egui::Ui)) {
        frame(ctx, pointer(pos, true), &mut body);
        frame(ctx, pointer(pos, false), &mut body);
    }

    #[test]
    fn switch_label_toggles_and_disabled_switch_preserves_value() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let mut value = false;
        let mut rect = egui::Rect::NOTHING;
        frame(&ctx, vec![], |ui| {
            rect = switch(ui, &mut value, "Magnet recesses").rect;
        });
        let pos = egui::pos2(rect.left() + 10.0, rect.center().y);
        frame(&ctx, pointer(pos, true), |ui| {
            switch(ui, &mut value, "Magnet recesses");
        });
        let mut changed = false;
        frame(&ctx, pointer(pos, false), |ui| {
            changed |= switch(ui, &mut value, "Magnet recesses").changed();
        });
        assert!(
            value && changed,
            "clicking the label enables the switch and reports the edit"
        );
        for pressed in [true, false] {
            frame(&ctx, pointer(pos, pressed), |ui| {
                ui.add_enabled_ui(false, |ui| {
                    switch(ui, &mut value, "Magnet recesses");
                });
            });
        }
        assert!(value, "a disabled switch ignores pointer activation");
    }

    #[test]
    fn painted_slider_keeps_pointer_editing() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let mut value = 0.0_f64;
        let mut changed = false;
        let mut draw = |ui: &mut egui::Ui| {
            changed |= slider_field(
                ui,
                "Height",
                &mut value,
                0.0..=100.0,
                |v| format!("{v:.0}"),
                "mm",
                None,
            );
        };
        frame(&ctx, vec![], &mut draw);
        frame(&ctx, pointer(egui::pos2(160.0, 32.0), true), &mut draw);
        frame(&ctx, pointer(egui::pos2(160.0, 32.0), false), &mut draw);
        assert!(
            changed && (40.0..60.0).contains(&value),
            "the visible rail remains an editable slider, got {value}"
        );
    }

    #[test]
    fn focused_switch_supports_space_activation() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let mut value = false;
        frame(&ctx, vec![], |ui| {
            let response = switch(ui, &mut value, "Magnet recesses");
            response.request_focus();
        });
        let mut changed = false;
        frame(
            &ctx,
            vec![egui::Event::Key {
                key: egui::Key::Space,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            }],
            |ui| {
                changed |= switch(ui, &mut value, "Magnet recesses").changed();
            },
        );
        assert!(
            value && changed,
            "Space toggles the focused switch and reports the edit"
        );
    }

    #[test]
    fn window_buttons_dispatch_native_commands_without_starting_a_drag() {
        for index in 0..3 {
            let ctx = egui::Context::default();
            theme::apply(&ctx);
            let draw = |ui: &mut egui::Ui| {
                window_drag(ui);
                ui.horizontal(window_controls);
            };
            frame(&ctx, vec![], draw);
            let pos = egui::pos2(7.0 + index as f32 * 22.0, 11.0);
            frame(&ctx, pointer(pos, true), draw);
            let output = frame(&ctx, pointer(pos, false), draw);
            let commands = &output.viewport_output[&egui::ViewportId::ROOT].commands;
            assert!(
                commands.iter().any(|command| matches!(
                    (index, command),
                    (0, egui::ViewportCommand::Close)
                        | (1, egui::ViewportCommand::Minimized(true))
                        | (2, egui::ViewportCommand::Maximized(true))
                )),
                "window button {index} dispatches its native command, got {commands:?}"
            );
            assert!(
                !commands
                    .iter()
                    .any(|command| matches!(command, egui::ViewportCommand::StartDrag)),
                "a window-button click does not also drag the toolbar"
            );
        }
    }

    #[test]
    fn a_segmented_control_takes_a_click_in_the_cell_it_draws() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let mut current = 0_u8;
        let mut rect = egui::Rect::NOTHING;
        let options = [(0_u8, "Shape"), (1, "Walls"), (2, "Cuts")];
        frame(&ctx, vec![], |ui| {
            segmented(ui, &mut current, &options, true);
            rect = ui.min_rect();
        });
        let mut changed = false;
        let cell = rect.width() / 3.0;
        click(&ctx, egui::pos2(rect.left() + 2.5 * cell, rect.top() + 15.0), |ui| {
            changed |= segmented(ui, &mut current, &options, true).changed();
        });
        assert!(
            changed && current == 2,
            "clicking the third cell chooses the third option, got {current}"
        );
    }

    #[test]
    fn a_focused_segmented_control_moves_its_choice_with_the_arrow_keys() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let mut current = 0_u8;
        let options = [(0_u8, "Shape"), (1, "Walls"), (2, "Cuts")];
        frame(&ctx, vec![], |ui| {
            segmented(ui, &mut current, &options, true).request_focus();
        });
        let mut changed = false;
        frame(
            &ctx,
            vec![egui::Event::Key {
                key: egui::Key::ArrowRight,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            }],
            |ui| {
                changed |= segmented(ui, &mut current, &options, true).changed();
            },
        );
        assert!(
            changed && current == 1,
            "the right arrow moves a focused segmented control on by one, got {current}"
        );
    }

    #[test]
    fn a_pop_up_button_opens_and_reports_the_option_chosen() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let options = [(10_u32, "Prusa"), (20, "Bambu"), (30, "Voron")];
        let mut rect = egui::Rect::NOTHING;
        let mut picked = None;
        frame(&ctx, vec![], |ui| {
            popup_button(ui, "printer", "Prusa", &options);
            rect = ui.min_rect();
        });
        click(&ctx, rect.center(), |ui| {
            popup_button(ui, "printer", "Prusa", &options);
        });
        let row = egui::pos2(
            rect.center().x,
            rect.bottom() + theme::CONTROL_HEIGHT * 1.5,
        );
        frame(&ctx, vec![], |ui| {
            popup_button(ui, "printer", "Prusa", &options);
        });
        frame(&ctx, pointer(row, true), |ui| {
            popup_button(ui, "printer", "Prusa", &options);
        });
        frame(&ctx, pointer(row, false), |ui| {
            picked = picked.or(popup_button(ui, "printer", "Prusa", &options));
        });
        assert_eq!(
            picked,
            Some(20),
            "clicking the second menu row reports the second option"
        );
    }

    #[test]
    fn a_number_field_edits_the_value_it_is_given() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let mut value = 1.2_f64;
        let mut rect = egui::Rect::NOTHING;
        frame(&ctx, vec![], |ui| {
            rect = number_field(ui, &mut value, 0.4..=4.0, 0.05, " mm", 90.0).rect;
        });
        let start = rect.center();
        let mut draw = |ui: &mut egui::Ui| {
            number_field(ui, &mut value, 0.4..=4.0, 0.05, " mm", 90.0);
        };
        frame(&ctx, pointer(start, true), &mut draw);
        frame(
            &ctx,
            vec![egui::Event::PointerMoved(start + egui::vec2(20.0, 0.0))],
            &mut draw,
        );
        frame(&ctx, pointer(start + egui::vec2(20.0, 0.0), false), &mut draw);
        assert!(
            value > 1.2,
            "dragging a number field to the right raises its value, got {value}"
        );
        assert!(
            value <= 4.0,
            "a number field stays inside the range it was given, got {value}"
        );
    }

    #[test]
    fn a_headless_surface_paints_its_tint_rather_than_nothing() {
        let ctx = egui::Context::default();
        theme::apply(&ctx);
        let rect = egui::Rect::from_min_size(Pos2::ZERO, egui::vec2(100.0, 40.0));
        let glass = material::Glass::panel(&ctx);
        let egui::Shape::Vec(shapes) = glass_shape(&ctx, rect, glass) else {
            panic!("a glass surface is its shadow and its own surface");
        };
        assert!(
            shapes.iter().any(|shape| matches!(
                shape,
                egui::Shape::Path(path) if path.fill == glass.tint
            )),
            "with no preview installed the surface falls back to its own opaque tint"
        );
    }
}
