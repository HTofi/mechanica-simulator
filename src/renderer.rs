use crate::camera::Camera;
use crate::model::{Body, JointKind, ObjectId, Scene, Shape, Vec2};
use crate::tools::{Tool, ToolState};
use eframe::egui::{Color32, Painter, Pos2, Rect, Shape as EguiShape, Stroke};

const GRID: Color32 = Color32::from_rgb(43, 50, 59);
const AXIS: Color32 = Color32::from_rgb(65, 76, 87);
const SELECTED: Color32 = Color32::from_rgb(255, 194, 75);
const PREVIEW: Color32 = Color32::from_rgb(125, 211, 192);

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
            let edge = camera.world_to_screen(viewport, body.world_point(Vec2::new(*radius, 0.0)));
            painter.line_segment(
                [center, edge],
                Stroke::new(1.5, Color32::from_rgb(35, 42, 50)),
            );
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
    painter.add(EguiShape::line(
        points,
        Stroke::new(2.0, Color32::from_rgb(125, 211, 192)),
    ));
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
