//! Continuous rounded corners, which is what the appearance rounds every
//! surface and control with. A circular arc meets a straight run with its
//! curvature jumping from zero to `1/r`, and the eye reads that discontinuity as
//! a pinch; a superellipse quarter meets the same run with curvature zero, which
//! is the property Apple's continuous corner is defined by. One exponent and one
//! extent describe every corner in the window, and both the painter here and the
//! glass shader in `material.wgsl` build their corners from them, so a control's
//! painted outline and the surface refracting behind it are the same shape.

use eframe::egui::{self, Color32, Pos2, Rect, Shape, Stroke};

use crate::theme;

/// The angles a quarter corner is sampled at. Twelve is below half a logical
/// pixel of chord error on the largest corner the window draws.
const SEGMENTS: usize = 12;

/// The reach of a corner of nominal radius `radius`, clamped to the half-extent
/// of `rect` so the four corners of a short control cannot overlap.
fn reach(rect: Rect, radius: f32) -> f32 {
    (radius * theme::SQUIRCLE_EXTENT).min(rect.width().min(rect.height()) / 2.0)
}

/// Appends one quarter of the superellipse `|dx/a|^n + |dy/a|^n = 1` about
/// `centre`, in the quadrant `(sx, sy)` points into, running from the horizontal
/// axis to the vertical one when `forward` and the other way when not.
fn corner(points: &mut Vec<Pos2>, centre: Pos2, a: f32, sx: f32, sy: f32, forward: bool) {
    let power = 2.0 / theme::SQUIRCLE_EXPONENT;
    for step in 0..=SEGMENTS {
        let index = if forward { step } else { SEGMENTS - step };
        let angle = std::f32::consts::FRAC_PI_2 * index as f32 / SEGMENTS as f32;
        let (sin, cos) = angle.sin_cos();
        points.push(egui::pos2(
            centre.x + sx * a * cos.abs().powf(power),
            centre.y + sy * a * sin.abs().powf(power),
        ));
    }
}

/// The closed outline of `rect` with continuous corners of nominal `radius`, in
/// screen coordinates and wound clockwise, starting at the left edge where the
/// top-left corner leaves it.
pub fn outline(rect: Rect, radius: f32) -> Vec<Pos2> {
    assert!(
        rect.width() >= 0.0 && rect.height() >= 0.0,
        "a squircle is drawn around a rectangle of non-negative extent, not {rect:?}"
    );
    let a = reach(rect, radius.max(0.0));
    if a <= 0.0 {
        return vec![
            rect.left_top(),
            rect.right_top(),
            rect.right_bottom(),
            rect.left_bottom(),
        ];
    }
    let mut points = Vec::with_capacity(4 * (SEGMENTS + 1));
    corner(&mut points, egui::pos2(rect.left() + a, rect.top() + a), a, -1.0, -1.0, true);
    corner(&mut points, egui::pos2(rect.right() - a, rect.top() + a), a, 1.0, -1.0, false);
    corner(&mut points, egui::pos2(rect.right() - a, rect.bottom() - a), a, 1.0, 1.0, true);
    corner(&mut points, egui::pos2(rect.left() + a, rect.bottom() - a), a, -1.0, 1.0, false);
    points
}

/// That outline filled, and outlined by `stroke` where one is supplied.
pub fn shape(rect: Rect, radius: f32, fill: Color32, stroke: Stroke) -> Shape {
    Shape::convex_polygon(outline(rect, radius), fill, stroke)
}

/// That outline as a hairline alone, for a control that is drawn by its edge.
pub fn stroked(rect: Rect, radius: f32, stroke: Stroke) -> Shape {
    Shape::closed_line(outline(rect, radius), stroke)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A rectangle wide enough that its four corners do not meet.
    fn box_rect() -> Rect {
        Rect::from_min_size(egui::pos2(10.0, 20.0), egui::vec2(120.0, 60.0))
    }

    #[test]
    fn a_corner_stays_inside_its_rectangle_and_reaches_every_edge() {
        let rect = box_rect();
        let points = outline(rect, 12.0);
        for point in &points {
            assert!(
                rect.expand(1e-4).contains(*point),
                "every point of a squircle lies in the rectangle it rounds, but {point:?} does not"
            );
        }
        for reach in [
            points.iter().map(|p| p.x).fold(f32::MAX, f32::min),
            points.iter().map(|p| p.y).fold(f32::MAX, f32::min),
        ]
        .into_iter()
        .zip([rect.left(), rect.top()])
        {
            assert!(
                (reach.0 - reach.1).abs() < 1e-4,
                "a squircle touches each edge of its rectangle, {} against {}",
                reach.0,
                reach.1
            );
        }
    }

    #[test]
    fn a_continuous_corner_is_fuller_than_the_circular_arc_of_the_same_radius() {
        let rect = box_rect();
        let radius = 16.0;
        let points = outline(rect, radius);
        let corner = egui::pos2(rect.left(), rect.top());
        let nearest = points
            .iter()
            .map(|p| (*p - corner).length())
            .fold(f32::MAX, f32::min);
        let circular = radius * (1.0 - 1.0 / std::f32::consts::SQRT_2) * std::f32::consts::SQRT_2;
        assert!(
            nearest < circular,
            "a continuous corner cuts less off the square than the arc of the same radius, {nearest} against {circular}"
        );
        assert!(
            nearest > 0.0,
            "a continuous corner still leaves the corner point outside the shape"
        );
    }

    #[test]
    fn a_corner_never_outgrows_the_control_it_rounds() {
        let squat = Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(20.0, 8.0));
        let points = outline(squat, 40.0);
        for point in &points {
            assert!(
                squat.expand(1e-4).contains(*point),
                "a radius larger than the control clamps rather than escaping it, {point:?}"
            );
        }
        let top: Vec<f32> = points
            .iter()
            .filter(|p| (p.y - squat.top()).abs() < 1e-4)
            .map(|p| p.x)
            .collect();
        assert!(
            top.iter().any(|x| *x < squat.center().x) && top.iter().any(|x| *x > squat.center().x),
            "a fully clamped squircle still runs straight across the middle of its long edge, got {top:?}"
        );
    }
}
