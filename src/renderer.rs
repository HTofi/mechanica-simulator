use crate::camera::Camera;
use crate::model::{Body, JointKind, ObjectId, Scene, Shape, Vec2};
use crate::tools::{Tool, ToolState};
use eframe::egui::{Color32, Mesh, Painter, Pos2, Rect, Shape as EguiShape, Stroke, pos2};

const GRID: Color32 = Color32::from_rgb(139, 184, 214);
const AXIS: Color32 = Color32::from_rgb(91, 145, 184);
const SELECTED: Color32 = Color32::from_rgb(255, 145, 0);
const PREVIEW: Color32 = Color32::from_rgb(0, 130, 145);

pub fn draw_background(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    kill_radius: Option<f32>,
) {
    const SKY_TOP: Color32 = Color32::from_rgb(82, 164, 226);
    const SKY_BOTTOM: Color32 = Color32::from_rgb(190, 222, 242);
    const NIGHT: Color32 = Color32::from_rgb(7, 14, 32);
    const COLUMNS: usize = 32;
    const ROWS: usize = 20;
    let mut mesh = Mesh::default();
    for row in 0..=ROWS {
        for column in 0..=COLUMNS {
            let screen = pos2(
                viewport.left() + viewport.width() * column as f32 / COLUMNS as f32,
                viewport.top() + viewport.height() * row as f32 / ROWS as f32,
            );
            let world = camera.screen_to_world(viewport, screen);
            let sky = mix_color(SKY_TOP, SKY_BOTTOM, row as f32 / ROWS as f32);
            let dimming = background_dimming(world, kill_radius);
            mesh.colored_vertex(screen, mix_color(sky, NIGHT, dimming));
        }
    }
    for row in 0..ROWS {
        for column in 0..COLUMNS {
            let top_left = (row * (COLUMNS + 1) + column) as u32;
            let bottom_left = top_left + COLUMNS as u32 + 1;
            mesh.add_triangle(top_left, bottom_left, top_left + 1);
            mesh.add_triangle(top_left + 1, bottom_left, bottom_left + 1);
        }
    }
    painter.add(EguiShape::mesh(mesh));
    if let Some(radius) = kill_radius {
        draw_stars(painter, viewport, camera, radius);
    }
}

fn background_dimming(world: Vec2, kill_radius: Option<f32>) -> f32 {
    kill_radius.map_or(0.0, |radius| {
        smooth_step((world.length() / radius - 0.15) / 0.85)
    })
}

fn mix_color(a: Color32, b: Color32, amount: f32) -> Color32 {
    let channel = |a: u8, b: u8| (a as f32 + (b as f32 - a as f32) * amount).round() as u8;
    Color32::from_rgb(
        channel(a.r(), b.r()),
        channel(a.g(), b.g()),
        channel(a.b(), b.b()),
    )
}

fn smooth_step(value: f32) -> f32 {
    let value = value.clamp(0.0, 1.0);
    value * value * (3.0 - 2.0 * value)
}

fn hash01(mut value: u32) -> f32 {
    value ^= value >> 16;
    value = value.wrapping_mul(0x7feb352d);
    value ^= value >> 15;
    value = value.wrapping_mul(0x846ca68b);
    value ^= value >> 16;
    value as f32 / u32::MAX as f32
}

fn draw_stars(painter: &Painter, viewport: Rect, camera: Camera, radius: f32) {
    const SPACING: f32 = 72.0;
    let columns = (viewport.width() / SPACING).ceil() as i32;
    let rows = (viewport.height() / SPACING).ceil() as i32;
    for cell_y in 0..=rows {
        for cell_x in 0..=columns {
            let seed =
                (cell_x as u32).wrapping_mul(0x9e3779b1) ^ (cell_y as u32).wrapping_mul(0x85ebca6b);
            let screen = pos2(
                viewport.left() + (cell_x as f32 + 0.1 + hash01(seed) * 0.8) * SPACING,
                viewport.top() + (cell_y as f32 + 0.1 + hash01(seed ^ 1) * 0.8) * SPACING,
            );
            let world = camera.screen_to_world(viewport, screen);
            let dimming = background_dimming(world, Some(radius));
            let visibility = smooth_step((dimming - 0.08) / 0.72);
            if visibility == 0.0 {
                continue;
            }
            let brightness = 200.0 + hash01(seed ^ 2) * 55.0;
            let alpha = (visibility * brightness).round() as u8;
            let size = 0.9 + hash01(seed ^ 3) * 1.3;
            painter.circle_filled(
                screen,
                size,
                Color32::from_rgba_unmultiplied(235, 242, 255, alpha),
            );
        }
    }
}

pub fn draw_scene(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    scene: &Scene,
    selected: Option<ObjectId>,
    show_grid: bool,
) {
    if show_grid {
        draw_grid(painter, viewport, camera);
    }
    if let Some(radius) = scene.kill_radius {
        painter.circle_stroke(
            camera.world_to_screen(viewport, Vec2::ZERO),
            radius * camera.pixels_per_meter,
            Stroke::new(1.5, Color32::from_rgb(91, 73, 71)),
        );
    }
    for body in &scene.bodies {
        draw_body(painter, viewport, camera, body, selected == Some(body.id));
    }
    for joint in &scene.joints {
        let a = endpoint_world(scene, joint.body_a, joint.anchor_a);
        let b = endpoint_world(scene, joint.body_b, joint.anchor_b);
        let (Some(a), Some(b)) = (a, b) else {
            continue;
        };
        let a = camera.world_to_screen(viewport, a);
        let b = camera.world_to_screen(viewport, b);
        match joint.kind {
            JointKind::Revolute { .. } => {
                painter.line_segment([a, b], Stroke::new(2.0, Color32::from_rgb(220, 165, 90)));
                painter.circle_filled(a, 6.0, Color32::from_rgb(35, 39, 45));
                painter.circle_stroke(a, 6.0, Stroke::new(2.0, SELECTED));
            }
            JointKind::Spring { .. } => draw_spring(painter, a, b),
        }
    }
}

pub fn draw_tool_preview(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    tool: Tool,
    state: &ToolState,
) {
    let stroke = Stroke::new(2.0, PREVIEW);
    if let (Some(start), Some(current)) = (state.start, state.current) {
        let a = camera.world_to_screen(viewport, start);
        let b = camera.world_to_screen(viewport, current);
        match tool {
            Tool::Box => {
                let rect = Rect::from_two_pos(a, b);
                painter.rect(
                    rect,
                    3.0,
                    Color32::from_rgba_unmultiplied(125, 211, 192, 35),
                    stroke,
                    eframe::egui::StrokeKind::Inside,
                );
            }
            Tool::Circle => {
                painter.circle(
                    a,
                    start.distance(current) * camera.pixels_per_meter,
                    Color32::from_rgba_unmultiplied(125, 211, 192, 35),
                    stroke,
                );
            }
            Tool::Plane => {
                painter.line_segment([a, b], Stroke::new(5.0, PREVIEW));
            }
            _ => {}
        }
    }
    if tool == Tool::Polygon {
        let points: Vec<_> = state
            .polygon
            .iter()
            .map(|point| camera.world_to_screen(viewport, *point))
            .collect();
        for pair in points.windows(2) {
            painter.line_segment([pair[0], pair[1]], stroke);
        }
        for point in &points {
            painter.circle_filled(*point, 4.0, PREVIEW);
        }
        if let (Some(last), Some(current)) = (points.last(), state.current) {
            painter.line_segment(
                [*last, camera.world_to_screen(viewport, current)],
                Stroke::new(1.0, PREVIEW),
            );
        }
    }
    if let Some(first) = state.joint_first {
        let start = camera.world_to_screen(viewport, first.world);
        painter.circle_stroke(start, 8.0, Stroke::new(2.0, SELECTED));
        if let Some(current) = state.current {
            painter.line_segment([start, camera.world_to_screen(viewport, current)], stroke);
        }
    }
}

fn draw_body(painter: &Painter, viewport: Rect, camera: Camera, body: &Body, selected: bool) {
    let color =
        Color32::from_rgba_unmultiplied(body.color[0], body.color[1], body.color[2], body.color[3]);
    let stroke = if selected {
        Stroke::new(3.0, SELECTED)
    } else {
        Stroke::new(1.5, Color32::from_rgb(25, 29, 34))
    };
    let center = camera.world_to_screen(viewport, body.position);
    match &body.shape {
        Shape::Circle { radius } => {
            let radius_pixels = radius * camera.pixels_per_meter;
            painter.circle(center, radius_pixels, color, stroke);
            let marker =
                camera.world_to_screen(viewport, body.world_point(Vec2::new(*radius * 0.8, 0.0)));
            let marker_radius = (radius_pixels * 0.12).max(1.5).min(radius_pixels * 0.3);
            painter.circle_filled(marker, marker_radius, Color32::WHITE);
        }
        Shape::Box { half_extents } => {
            let local = [
                Vec2::new(-half_extents.x, -half_extents.y),
                Vec2::new(half_extents.x, -half_extents.y),
                Vec2::new(half_extents.x, half_extents.y),
                Vec2::new(-half_extents.x, half_extents.y),
            ];
            draw_polygon(painter, viewport, camera, body, &local, color, stroke);
        }
        Shape::Polygon { vertices } => {
            draw_polygon(painter, viewport, camera, body, vertices, color, stroke);
        }
    }
}

fn draw_polygon(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    body: &Body,
    vertices: &[Vec2],
    color: Color32,
    stroke: Stroke,
) {
    let points = vertices
        .iter()
        .map(|point| camera.world_to_screen(viewport, body.world_point(*point)))
        .collect();
    painter.add(EguiShape::convex_polygon(points, color, stroke));
}

fn draw_spring(painter: &Painter, a: Pos2, b: Pos2) {
    let delta = b - a;
    let length = delta.length();
    if length < 1.0 {
        return;
    }
    let direction = delta / length;
    let normal = Pos2::new(-direction.y, direction.x).to_vec2();
    let coils = (length / 12.0).round().clamp(4.0, 20.0) as usize;
    let mut points = Vec::with_capacity(coils * 2 + 2);
    points.push(a);
    for index in 1..coils * 2 {
        let amount = index as f32 / (coils * 2) as f32;
        let side = if index % 2 == 0 { -1.0 } else { 1.0 };
        points.push(a + delta * amount + normal * side * 5.0);
    }
    points.push(b);
    painter.add(EguiShape::line(points, Stroke::new(2.0, PREVIEW)));
}

fn endpoint_world(scene: &Scene, id: Option<ObjectId>, anchor: Vec2) -> Option<Vec2> {
    match id {
        Some(id) => scene.body(id).map(|body| body.world_point(anchor)),
        None => Some(anchor),
    }
}

fn draw_grid(painter: &Painter, viewport: Rect, camera: Camera) {
    let top_left = camera.screen_to_world(viewport, viewport.left_top());
    let bottom_right = camera.screen_to_world(viewport, viewport.right_bottom());
    let spacing = grid_spacing(camera.pixels_per_meter);
    let start_x = (bottom_right.x / spacing).floor() * spacing;
    let start_y = (top_left.y / spacing).floor() * spacing;
    let mut x = start_x;
    while x <= top_left.x + spacing {
        let screen_x = camera.world_to_screen(viewport, Vec2::new(x, 0.0)).x;
        painter.line_segment(
            [
                Pos2::new(screen_x, viewport.top()),
                Pos2::new(screen_x, viewport.bottom()),
            ],
            Stroke::new(1.0, if x.abs() < spacing * 0.1 { AXIS } else { GRID }),
        );
        x += spacing;
    }
    let mut y = start_y;
    while y <= bottom_right.y + spacing {
        let screen_y = camera.world_to_screen(viewport, Vec2::new(0.0, y)).y;
        painter.line_segment(
            [
                Pos2::new(viewport.left(), screen_y),
                Pos2::new(viewport.right(), screen_y),
            ],
            Stroke::new(1.0, if y.abs() < spacing * 0.1 { AXIS } else { GRID }),
        );
        y += spacing;
    }
}

fn grid_spacing(pixels_per_meter: f32) -> f32 {
    let target = 55.0 / pixels_per_meter;
    let magnitude = 10.0_f32.powf(target.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|multiplier| multiplier * magnitude)
        .find(|spacing| *spacing >= target)
        .unwrap_or(10.0 * magnitude)
}

pub fn draw_rounded_canvas(
    painter: &Painter,
    viewport: Rect,
    radius: f32,
    outside: Color32,
    border: Stroke,
) {
    let radius = radius
        .min(viewport.width() / 2.0)
        .min(viewport.height() / 2.0)
        .max(0.0);
    if radius == 0.0 {
        return;
    }
    const SEGMENTS: usize = 16;
    for (corner, center, start_angle) in [
        (
            viewport.left_top(),
            pos2(viewport.left() + radius, viewport.top() + radius),
            std::f32::consts::PI,
        ),
        (
            viewport.right_top(),
            pos2(viewport.right() - radius, viewport.top() + radius),
            std::f32::consts::PI * 1.5,
        ),
        (
            viewport.right_bottom(),
            pos2(viewport.right() - radius, viewport.bottom() - radius),
            0.0,
        ),
        (
            viewport.left_bottom(),
            pos2(viewport.left() + radius, viewport.bottom() - radius),
            std::f32::consts::PI * 0.5,
        ),
    ] {
        let mut mesh = Mesh::default();
        mesh.colored_vertex(corner, outside);
        for step in 0..=SEGMENTS {
            let angle = start_angle + step as f32 / SEGMENTS as f32 * std::f32::consts::PI * 0.5;
            mesh.colored_vertex(
                pos2(
                    center.x + radius * angle.cos(),
                    center.y + radius * angle.sin(),
                ),
                outside,
            );
        }
        for step in 0..SEGMENTS {
            mesh.add_triangle(0, step as u32 + 1, step as u32 + 2);
        }
        painter.add(EguiShape::mesh(mesh));
    }
    painter.rect_stroke(viewport, radius, border, eframe::egui::StrokeKind::Inside);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn background_dimming_tracks_kill_radius() {
        assert_eq!(background_dimming(Vec2::ZERO, Some(100.0)), 0.0);
        assert_eq!(background_dimming(Vec2::new(100.0, 0.0), Some(100.0)), 1.0);
        assert_eq!(background_dimming(Vec2::new(200.0, 0.0), Some(100.0)), 1.0);
        assert_eq!(background_dimming(Vec2::new(200.0, 0.0), None), 0.0);
    }
}
