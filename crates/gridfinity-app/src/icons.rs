//! Resolution-independent toolbar and control symbols use the same stroke weight
//! and optical box in both appearances. Geometry is normalized within the symbol
//! box, while dimensions and colors come from the shared theme. A symbol is
//! painted into a rectangle the caller has already allocated, so a control
//! decides its own hit area and a symbol only decides what stands in it.

use eframe::egui::{self, Color32, Pos2, Rect, Stroke};

use crate::theme;

#[derive(Clone, Copy)]
pub enum Icon {
    Export,
    Pieces,
    Copy,
    Close,
    Check,
    Plus,
    Minus,
    ChevronDown,
    ChevronUpDown,
    Reset,
    Gaps,
    Collapse,
}

/// Maps a control's action to its line symbol, centered in the supplied logical
/// rectangle and drawn in the appearance's ordinary ink.
pub fn paint(ui: &egui::Ui, rect: Rect, icon: Icon) {
    paint_in(ui, rect, icon, theme::color(ui.ctx(), theme::TEXT));
}

/// The same symbol in a stated color, for a control whose label is not the
/// panel's ink -- a selected segment, or a destructive row control.
pub fn paint_in(ui: &egui::Ui, rect: Rect, icon: Icon, ink: Color32) {
    let box_rect = Rect::from_center_size(rect.center(), egui::Vec2::splat(theme::ICON_SIZE));
    let point = |x: f32, y: f32| -> Pos2 { box_rect.min + box_rect.size() * egui::vec2(x, y) };
    let stroke = Stroke::new(theme::ICON_STROKE, ink);
    let path = |points: &[(f32, f32)]| {
        ui.painter().add(egui::Shape::line(
            points.iter().map(|&(x, y)| point(x, y)).collect(),
            stroke,
        ));
    };
    match icon {
        Icon::Check => path(&[(0.20, 0.51), (0.41, 0.72), (0.80, 0.28)]),
        Icon::Export => {
            path(&[
                (0.3, 0.43),
                (0.16, 0.43),
                (0.16, 0.92),
                (0.84, 0.92),
                (0.84, 0.43),
                (0.7, 0.43),
            ]);
            path(&[(0.5, 0.65), (0.5, 0.06)]);
            path(&[(0.29, 0.27), (0.5, 0.06), (0.71, 0.27)]);
        }
        Icon::Pieces => {
            path(&[
                (0.5, 0.08),
                (0.94, 0.3),
                (0.5, 0.52),
                (0.06, 0.3),
                (0.5, 0.08),
            ]);
            path(&[(0.06, 0.5), (0.5, 0.72), (0.94, 0.5)]);
            path(&[(0.06, 0.7), (0.5, 0.92), (0.94, 0.7)]);
        }
        Icon::Copy => {
            ui.painter().rect_stroke(
                Rect::from_min_max(point(0.33, 0.3), point(0.88, 0.94)),
                theme::ICON_CORNER_RADIUS,
                stroke,
                egui::StrokeKind::Inside,
            );
            path(&[
                (0.23, 0.71),
                (0.12, 0.71),
                (0.12, 0.06),
                (0.67, 0.06),
                (0.67, 0.2),
            ]);
        }
        Icon::Close => {
            path(&[(0.26, 0.26), (0.74, 0.74)]);
            path(&[(0.74, 0.26), (0.26, 0.74)]);
        }
        Icon::Plus => {
            path(&[(0.5, 0.2), (0.5, 0.8)]);
            path(&[(0.2, 0.5), (0.8, 0.5)]);
        }
        Icon::Minus => path(&[(0.2, 0.5), (0.8, 0.5)]),
        Icon::ChevronDown => path(&[(0.28, 0.41), (0.5, 0.63), (0.72, 0.41)]),
        Icon::Collapse => path(&[(0.41, 0.28), (0.63, 0.5), (0.41, 0.72)]),
        Icon::ChevronUpDown => {
            path(&[(0.3, 0.42), (0.5, 0.22), (0.7, 0.42)]);
            path(&[(0.3, 0.58), (0.5, 0.78), (0.7, 0.58)]);
        }
        Icon::Reset => {
            let arc: Vec<(f32, f32)> = (0..=24)
                .map(|step| {
                    let angle = std::f32::consts::TAU * (0.12 + 0.76 * step as f32 / 24.0);
                    (0.5 + 0.33 * angle.cos(), 0.5 + 0.33 * angle.sin())
                })
                .collect();
            path(&arc);
            path(&[(0.62, 0.06), (0.79, 0.2), (0.62, 0.31)]);
        }
        Icon::Gaps => {
            for (left, right) in [(0.0, 0.34), (0.66, 1.0)] {
                ui.painter().rect_stroke(
                    Rect::from_min_max(point(left, 0.24), point(right, 0.76)),
                    theme::ICON_CORNER_RADIUS,
                    stroke,
                    egui::StrokeKind::Inside,
                );
            }
            for direction in [-1.0_f32, 1.0] {
                let tip = 0.5 + direction * 0.13;
                path(&[(0.5, 0.5), (tip, 0.5)]);
                path(&[
                    (tip - direction * 0.06, 0.43),
                    (tip, 0.5),
                    (tip - direction * 0.06, 0.57),
                ]);
            }
        }
    }
}
