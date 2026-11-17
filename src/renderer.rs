use crate::camera::Camera;
use crate::model::{
    Body, DEFAULT_AXLE_MARKER_SIZE, DEFAULT_GLUE_MARKER_SIZE, FLUID_PARTICLE_RADIUS, FluidRegion,
    JointKind, ObjectId, Scene, Shape, Vec2, triangulate_polygon,
};
use crate::tools::{ResizeHandle, Tool, ToolState};
use crate::traces::{TraceSession, faded_color};
use eframe::egui::{Color32, Mesh, Painter, Pos2, Rect, Shape as EguiShape, Stroke, pos2};
use std::collections::HashMap;

const GRID: Color32 = Color32::from_rgba_unmultiplied_const(255, 255, 255, 110);
const AXIS: Color32 = Color32::from_rgba_unmultiplied_const(255, 255, 255, 190);
const SELECTED: Color32 = Color32::from_rgb(255, 145, 0);
const PREVIEW: Color32 = Color32::from_rgb(0, 130, 145);

pub fn draw_background(painter: &Painter, viewport: Rect, top: [u8; 4], bottom: [u8; 4]) {
    const ROWS: usize = 32;
    let top = Color32::from_rgba_unmultiplied(top[0], top[1], top[2], top[3]);
    let bottom = Color32::from_rgba_unmultiplied(bottom[0], bottom[1], bottom[2], bottom[3]);
    let mut mesh = Mesh::default();
    for row in 0..=ROWS {
        let amount = row as f32 / ROWS as f32;
        let y = viewport.top() + viewport.height() * amount;
        let color = mix_color(top, bottom, amount);
        mesh.colored_vertex(pos2(viewport.left(), y), color);
        mesh.colored_vertex(pos2(viewport.right(), y), color);
    }
    for row in 0..ROWS {
        let top_left = (row * 2) as u32;
        let bottom_left = top_left + 2;
        mesh.add_triangle(top_left, bottom_left, top_left + 1);
        mesh.add_triangle(top_left + 1, bottom_left, bottom_left + 1);
    }
    painter.add(EguiShape::mesh(mesh));
}

fn mix_color(a: Color32, b: Color32, amount: f32) -> Color32 {
    let channel = |a: u8, b: u8| (a as f32 + (b as f32 - a as f32) * amount).round() as u8;
    Color32::from_rgba_unmultiplied(
        channel(a.r(), b.r()),
        channel(a.g(), b.g()),
        channel(a.b(), b.b()),
        channel(a.a(), b.a()),
    )
}

pub struct TrailView<'a> {
    pub traces: &'a HashMap<ObjectId, TraceSession>,
    pub time: f64,
}

const FLUID_DISC_SEGMENTS: u32 = 8;

fn fluid_mesh(viewport: Rect, camera: Camera, region: &FluidRegion) -> Mesh {
    let color = Color32::from_rgba_unmultiplied(
        region.color[0],
        region.color[1],
        region.color[2],
        region.color[3],
    );
    let radius = FLUID_PARTICLE_RADIUS * camera.pixels_per_meter;
    let mut mesh = Mesh::default();
    for particle in &region.particles {
        let center = camera.world_to_screen(viewport, particle.position);
        if center.x + radius < viewport.left()
            || center.x - radius > viewport.right()
            || center.y + radius < viewport.top()
            || center.y - radius > viewport.bottom()
        {
            continue;
        }

        let base = mesh.vertices.len() as u32;
        mesh.colored_vertex(center, color);
        for segment in 0..FLUID_DISC_SEGMENTS {
            let angle = segment as f32 / FLUID_DISC_SEGMENTS as f32 * std::f32::consts::TAU;
            let (sin, cos) = angle.sin_cos();
            mesh.colored_vertex(
                pos2(center.x + radius * cos, center.y + radius * sin),
                color,
            );
        }
        for segment in 0..FLUID_DISC_SEGMENTS {
            mesh.add_triangle(
                base,
                base + 1 + segment,
                base + 1 + (segment + 1) % FLUID_DISC_SEGMENTS,
            );
        }
    }
    mesh
}

pub fn draw_scene(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    scene: &Scene,
    trails: TrailView<'_>,
    selected: &[ObjectId],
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
    for region in &scene.fluids {
        if region.particles.is_empty() {
            continue;
        }
        let mesh = fluid_mesh(viewport, camera, region);
        if !mesh.indices.is_empty() {
            painter.add(EguiShape::mesh(mesh));
        }
    }
    for body in &scene.bodies {
        draw_body(painter, viewport, camera, body, selected.contains(&body.id));
    }
    for joint in &scene.joints {
        let world_a = endpoint_world(scene, joint.body_a, joint.anchor_a);
        let world_b = endpoint_world(scene, joint.body_b, joint.anchor_b);
        let (Some(world_a), Some(world_b)) = (world_a, world_b) else {
            continue;
        };
        let a = camera.world_to_screen(viewport, world_a);
        let b = camera.world_to_screen(viewport, world_b);
        match joint.kind {
            JointKind::Revolute { .. } => {
                painter.line_segment([a, b], Stroke::new(2.0, Color32::from_rgb(220, 165, 90)));
                let diameter = glue_marker_size_pixels(
                    joint.axle_marker_size.unwrap_or(DEFAULT_AXLE_MARKER_SIZE),
                    camera.pixels_per_meter,
                );
                painter.circle_filled(a, diameter * 0.5, Color32::from_rgb(35, 39, 45));
                painter.circle_stroke(a, diameter * 0.5, Stroke::new(2.0, SELECTED));
            }
            JointKind::Spring { .. } => {
                draw_spring(painter, a, b, camera.pixels_per_meter, joint.color);
            }
            JointKind::Fixed => {
                let color = Color32::from_rgba_unmultiplied(
                    joint.color[0],
                    joint.color[1],
                    joint.color[2],
                    joint.color[3],
                );
                painter.line_segment([a, b], Stroke::new(4.0, color));
                let rotation = joint
                    .body_a
                    .or(joint.body_b)
                    .and_then(|id| scene.body(id))
                    .map_or(0.0, |body| body.rotation);
                let world_size = joint.glue_marker_size.unwrap_or(DEFAULT_GLUE_MARKER_SIZE);
                for endpoint in [world_a, world_b] {
                    let points =
                        glue_marker_points(viewport, camera, endpoint, rotation, world_size);
                    painter.add(EguiShape::convex_polygon(
                        points.to_vec(),
                        color,
                        Stroke::new(0.0, color),
                    ));
                }
            }
        }
    }
    for tracer in &scene.tracers {
        let Some(session) = trails.traces.get(&tracer.id) else {
            continue;
        };
        let rendered_endpoint = scene
            .body(tracer.body)
            .map(|body| body.world_point(tracer.local_anchor));
        let mut mesh = Mesh::default();
        for (index, (a, b)) in session
            .points
            .iter()
            .zip(session.points.iter().skip(1))
            .enumerate()
        {
            let color_a = faded_color(tracer, trails.time, a.time);
            let color_b = faded_color(tracer, trails.time, b.time);
            if color_a[3] == 0 && color_b[3] == 0 {
                continue;
            }
            let b_position = if index + 2 == session.points.len() {
                rendered_endpoint.unwrap_or(b.position)
            } else {
                b.position
            };
            add_trace_segment(
                &mut mesh,
                camera.world_to_screen(viewport, a.position),
                camera.world_to_screen(viewport, b_position),
                tracer.stroke_width,
                Color32::from_rgba_unmultiplied(color_a[0], color_a[1], color_a[2], color_a[3]),
                Color32::from_rgba_unmultiplied(color_b[0], color_b[1], color_b[2], color_b[3]),
            );
        }
        if !mesh.indices.is_empty() {
            painter.add(EguiShape::mesh(mesh));
        }
    }
    for tracer in &scene.tracers {
        let Some(body) = scene.body(tracer.body) else {
            continue;
        };
        let center = camera.world_to_screen(viewport, body.world_point(tracer.local_anchor));
        let color = Color32::from_rgba_unmultiplied(
            tracer.color[0],
            tracer.color[1],
            tracer.color[2],
            tracer.color[3],
        );
        let radius = (tracer.stroke_width * 0.5).clamp(3.0, 12.0);
        painter.circle_filled(center, radius, color);
        painter.circle_stroke(
            center,
            radius,
            Stroke::new(1.5, Color32::from_rgb(25, 29, 34)),
        );
    }
}

pub fn resize_rotation_screen_position(viewport: Rect, camera: Camera, body: &Body) -> Pos2 {
    let (min, max) = body.shape.local_bounds();
    let top = camera.world_to_screen(
        viewport,
        body.world_point(Vec2::new((min.x + max.x) * 0.5, max.y)),
    );
    pos2(top.x, top.y - 24.0)
}

pub struct ResizeOverlay {
    pub active_handle: Option<ResizeHandle>,
    pub rotating: bool,
    pub angle_delta: Option<f32>,
    pub font_size: f32,
}

fn outward_guide_offset(center: Pos2, guide_midpoint: Pos2) -> eframe::egui::Vec2 {
    let direction = guide_midpoint - center;
    let length = direction.length();
    if length <= f32::EPSILON {
        eframe::egui::vec2(0.0, 16.0)
    } else {
        direction * (16.0 / length)
    }
}

fn label_offset_from_guide(
    guide_offset: eframe::egui::Vec2,
    text_size: eframe::egui::Vec2,
) -> eframe::egui::Vec2 {
    let direction = guide_offset.normalized();
    let text_projection = (direction.x.abs() * text_size.x + direction.y.abs() * text_size.y) * 0.5;
    direction * (16.0 + text_projection + 4.0)
}

pub fn draw_resize_overlay(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    body: &Body,
    overlay: ResizeOverlay,
) {
    let (min, max) = body.shape.local_bounds();
    let local = [Vec2::new(min.x, max.y), max, Vec2::new(max.x, min.y), min];
    let frame = local.map(|point| camera.world_to_screen(viewport, body.world_point(point)));
    painter.add(EguiShape::closed_line(
        frame.to_vec(),
        Stroke::new(1.5, SELECTED),
    ));
    for handle in ResizeHandle::ALL {
        let center =
            camera.world_to_screen(viewport, body.world_point(handle.local_position(min, max)));
        let color = if overlay.active_handle == Some(handle) {
            SELECTED
        } else {
            Color32::WHITE
        };
        painter.circle_filled(center, 5.0, color);
        painter.circle_stroke(center, 5.0, Stroke::new(1.5, PREVIEW));
    }
    let rotation_point = resize_rotation_screen_position(viewport, camera, body);
    let top_center = camera.world_to_screen(
        viewport,
        body.world_point(Vec2::new((min.x + max.x) * 0.5, max.y)),
    );
    painter.line_segment([top_center, rotation_point], Stroke::new(1.0, PREVIEW));
    painter.circle_filled(
        rotation_point,
        6.0,
        if overlay.rotating { SELECTED } else { PREVIEW },
    );
    painter.circle_stroke(rotation_point, 6.0, Stroke::new(1.5, Color32::WHITE));
    let guide_color = Color32::from_rgb(20, 25, 30);
    if let Some(delta) = overlay.angle_delta {
        painter.text(
            pos2(rotation_point.x, rotation_point.y - 12.0),
            eframe::egui::Align2::CENTER_BOTTOM,
            format!("{delta:+.1}°"),
            eframe::egui::FontId::proportional(overlay.font_size),
            guide_color,
        );
    }

    let font = eframe::egui::FontId::proportional(overlay.font_size);
    match &body.shape {
        Shape::Circle { radius } => {
            let center = camera.world_to_screen(viewport, body.position);
            painter.text(
                pos2(center.x + 10.0, center.y - 10.0),
                eframe::egui::Align2::LEFT_BOTTOM,
                format!("R {:.3} m", radius),
                font,
                guide_color,
            );
        }
        _ => {
            let center = camera.world_to_screen(viewport, body.position);
            let width_midpoint = pos2(
                (frame[3].x + frame[2].x) * 0.5,
                (frame[3].y + frame[2].y) * 0.5,
            );
            let width_offset = outward_guide_offset(center, width_midpoint);
            painter.line_segment(
                [frame[3] + width_offset, frame[2] + width_offset],
                Stroke::new(1.0, guide_color),
            );
            let width_label = painter.layout_no_wrap(
                format!("{:.3} m", max.x - min.x),
                font.clone(),
                guide_color,
            );
            let width_label_position =
                width_midpoint + label_offset_from_guide(width_offset, width_label.size());
            painter.galley(
                width_label_position - width_label.size() * 0.5,
                width_label,
                guide_color,
            );
            let height_midpoint = pos2(
                (frame[2].x + frame[1].x) * 0.5,
                (frame[2].y + frame[1].y) * 0.5,
            );
            let height_offset = outward_guide_offset(center, height_midpoint);
            painter.line_segment(
                [frame[2] + height_offset, frame[1] + height_offset],
                Stroke::new(1.0, guide_color),
            );
            let height_label =
                painter.layout_no_wrap(format!("{:.3} m", max.y - min.y), font, guide_color);
            let height_label_position =
                height_midpoint + label_offset_from_guide(height_offset, height_label.size());
            painter.galley(
                height_label_position - height_label.size() * 0.5,
                height_label,
                guide_color,
            );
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
            Tool::Select => {
                painter.rect(
                    Rect::from_two_pos(a, b),
                    0.0,
                    Color32::from_rgba_unmultiplied(255, 145, 0, 25),
                    Stroke::new(1.5, SELECTED),
                    eframe::egui::StrokeKind::Inside,
                );
            }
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
            Tool::Fluid => {
                painter.rect(
                    Rect::from_two_pos(a, b),
                    0.0,
                    Color32::from_rgba_unmultiplied(60, 140, 240, 60),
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
    let points: Vec<_> = vertices
        .iter()
        .map(|point| camera.world_to_screen(viewport, body.world_point(*point)))
        .collect();
    if let Some(triangles) = triangulate_polygon(vertices) {
        let mut mesh = Mesh::default();
        for point in &points {
            mesh.colored_vertex(*point, color);
        }
        for [a, b, c] in triangles {
            mesh.add_triangle(a, b, c);
        }
        painter.add(EguiShape::mesh(mesh));
    }
    painter.add(EguiShape::closed_line(points, stroke));
}

fn draw_spring(painter: &Painter, a: Pos2, b: Pos2, pixels_per_meter: f32, color: [u8; 4]) {
    let delta = b - a;
    let length = delta.length();
    if length < 1.0 {
        return;
    }
    let direction = delta / length;
    let normal = Pos2::new(-direction.y, direction.x).to_vec2();
    let thickness = (pixels_per_meter * 0.05).clamp(4.0, 7.0);
    let amplitude = (pixels_per_meter * 0.16)
        .clamp(6.0, 16.0)
        .min(length * 0.16);
    let coil_spacing = (pixels_per_meter * 0.22).clamp(11.0, 26.0);
    let coils = (length / coil_spacing).round().clamp(4.0, 24.0) as usize;
    let mut points = Vec::with_capacity(coils * 2 + 2);
    points.push(a);
    for index in 1..coils * 2 {
        let amount = index as f32 / (coils * 2) as f32;
        let side = if index % 2 == 0 { -1.0 } else { 1.0 };
        points.push(a + delta * amount + normal * side * amplitude);
    }
    points.push(b);
    let wire = Color32::from_rgba_unmultiplied(color[0], color[1], color[2], color[3]);
    let outline =
        Color32::from_rgba_unmultiplied(wire.r() / 3, wire.g() / 3, wire.b() / 3, wire.a());
    painter.add(EguiShape::line(
        points.clone(),
        Stroke::new(thickness + 2.0, outline),
    ));
    painter.add(EguiShape::line(points, Stroke::new(thickness, wire)));
    for endpoint in [a, b] {
        painter.circle_filled(endpoint, thickness * 1.25, outline);
        painter.circle_filled(endpoint, thickness * 0.55, wire);
    }
}

fn add_trace_segment(
    mesh: &mut Mesh,
    a: Pos2,
    b: Pos2,
    width: f32,
    color_a: Color32,
    color_b: Color32,
) {
    let delta = b - a;
    let length = delta.length();
    if length <= f32::EPSILON {
        return;
    }
    let normal = eframe::egui::vec2(-delta.y, delta.x) * (width * 0.5 / length);
    let base = mesh.vertices.len() as u32;
    for (position, color) in [
        (a + normal, color_a),
        (a - normal, color_a),
        (b + normal, color_b),
        (b - normal, color_b),
    ] {
        mesh.colored_vertex(position, color);
    }
    mesh.add_triangle(base, base + 1, base + 2);
    mesh.add_triangle(base + 1, base + 3, base + 2);
}

fn glue_marker_points(
    viewport: Rect,
    camera: Camera,
    center: Vec2,
    rotation: f32,
    world_size: f32,
) -> [Pos2; 4] {
    let half = world_size * 0.5;
    [
        Vec2::new(-half, -half),
        Vec2::new(half, -half),
        Vec2::new(half, half),
        Vec2::new(-half, half),
    ]
    .map(|point| camera.world_to_screen(viewport, center + point.rotate(rotation)))
}

fn glue_marker_size_pixels(world_size: f32, pixels_per_meter: f32) -> f32 {
    world_size * pixels_per_meter
}

fn endpoint_world(scene: &Scene, id: Option<ObjectId>, anchor: Vec2) -> Option<Vec2> {
    match id {
        Some(id) => scene.body(id).map(|body| body.world_point(anchor)),
        None => Some(anchor),
    }
}

struct GridCoordinates {
    vertical: Vec<(f32, f32)>,
    horizontal: Vec<(f32, f32)>,
}

fn grid_coordinates(viewport: Rect, camera: Camera) -> GridCoordinates {
    let top_left = camera.screen_to_world(viewport, viewport.left_top());
    let bottom_right = camera.screen_to_world(viewport, viewport.right_bottom());
    let spacing = grid_spacing(camera.pixels_per_meter);
    let mut vertical = Vec::new();
    let mut x = (top_left.x / spacing).floor() * spacing;
    while x <= bottom_right.x + spacing {
        vertical.push((camera.world_to_screen(viewport, Vec2::new(x, 0.0)).x, x));
        x += spacing;
    }
    let mut horizontal = Vec::new();
    let mut y = (bottom_right.y / spacing).floor() * spacing;
    while y <= top_left.y + spacing {
        horizontal.push((camera.world_to_screen(viewport, Vec2::new(0.0, y)).y, y));
        y += spacing;
    }
    GridCoordinates {
        vertical,
        horizontal,
    }
}

fn draw_grid(painter: &Painter, viewport: Rect, camera: Camera) {
    let GridCoordinates {
        vertical,
        horizontal,
    } = grid_coordinates(viewport, camera);
    for (screen, world) in vertical {
        grid_line(
            painter,
            [
                Pos2::new(screen, viewport.top()),
                Pos2::new(screen, viewport.bottom()),
            ],
            if world.abs() < grid_spacing(camera.pixels_per_meter) * 0.1 {
                AXIS
            } else {
                GRID
            },
        );
    }
    for (screen, world) in horizontal {
        grid_line(
            painter,
            [
                Pos2::new(viewport.left(), screen),
                Pos2::new(viewport.right(), screen),
            ],
            if world.abs() < grid_spacing(camera.pixels_per_meter) * 0.1 {
                AXIS
            } else {
                GRID
            },
        );
    }
}

fn grid_line(painter: &Painter, points: [Pos2; 2], color: Color32) {
    painter.line_segment(points, Stroke::new(1.0, color));
}

fn nice_length(target: f32) -> f32 {
    let magnitude = 10.0_f32.powf(target.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|multiplier| multiplier * magnitude)
        .find(|spacing| *spacing >= target)
        .unwrap_or(10.0 * magnitude)
}

pub fn grid_spacing(pixels_per_meter: f32) -> f32 {
    nice_length(55.0 / pixels_per_meter)
}

fn scale_length(pixels_per_meter: f32) -> f32 {
    nice_length(100.0 / pixels_per_meter)
}

pub fn draw_scale_indicator(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    font_size: f32,
    sky_bottom: [u8; 4],
) {
    let world_length = scale_length(camera.pixels_per_meter);
    let width = world_length * camera.pixels_per_meter;
    let end = pos2(viewport.right() - 20.0, viewport.bottom() - 22.0);
    let start = pos2(end.x - width, end.y);
    let background =
        Color32::from_rgba_unmultiplied(sky_bottom[0], sky_bottom[1], sky_bottom[2], sky_bottom[3]);
    let luminance = 0.2126 * background.r() as f32
        + 0.7152 * background.g() as f32
        + 0.0722 * background.b() as f32;
    let color = if luminance > 140.0 {
        Color32::from_rgb(35, 70, 100)
    } else {
        Color32::from_rgb(235, 240, 248)
    };
    painter.line_segment([start, end], Stroke::new(2.0, color));
    painter.line_segment(
        [
            start - eframe::egui::vec2(0.0, 5.0),
            start + eframe::egui::vec2(0.0, 5.0),
        ],
        Stroke::new(2.0, color),
    );
    painter.line_segment(
        [
            end - eframe::egui::vec2(0.0, 5.0),
            end + eframe::egui::vec2(0.0, 5.0),
        ],
        Stroke::new(2.0, color),
    );
    let label = if world_length < 1.0 {
        format!("{} cm", (world_length * 100.0).round())
    } else {
        format!("{world_length:.0} m")
    };
    painter.text(
        pos2(start.x + width / 2.0, start.y - 7.0),
        eframe::egui::Align2::CENTER_BOTTOM,
        label,
        eframe::egui::FontId::proportional(font_size),
        color,
    );
}

const CANVAS_CORNER_SEGMENTS: usize = 64;

fn corner_mask_mesh(
    corner: Pos2,
    center: Pos2,
    radius: f32,
    start_angle: f32,
    color: Color32,
) -> Mesh {
    let mut mesh = Mesh::default();
    mesh.colored_vertex(corner, color);
    for step in 0..=CANVAS_CORNER_SEGMENTS {
        let angle =
            start_angle + step as f32 / CANVAS_CORNER_SEGMENTS as f32 * std::f32::consts::PI * 0.5;
        mesh.colored_vertex(
            pos2(
                center.x + radius * angle.cos(),
                center.y + radius * angle.sin(),
            ),
            color,
        );
    }
    for step in 0..CANVAS_CORNER_SEGMENTS {
        mesh.add_triangle(0, step as u32 + 1, step as u32 + 2);
    }

    let transparent = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 0);
    let feather_start = mesh.vertices.len() as u32;
    for step in 0..=CANVAS_CORNER_SEGMENTS {
        let angle =
            start_angle + step as f32 / CANVAS_CORNER_SEGMENTS as f32 * std::f32::consts::PI * 0.5;
        let (sin, cos) = angle.sin_cos();
        mesh.colored_vertex(
            pos2(
                center.x + (radius - 1.0).max(0.0) * cos,
                center.y + (radius - 1.0).max(0.0) * sin,
            ),
            transparent,
        );
        mesh.colored_vertex(
            pos2(center.x + radius * cos, center.y + radius * sin),
            color,
        );
    }
    for step in 0..CANVAS_CORNER_SEGMENTS {
        let base = feather_start + step as u32 * 2;
        mesh.add_triangle(base, base + 1, base + 2);
        mesh.add_triangle(base + 1, base + 3, base + 2);
    }
    mesh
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
    let outward = 1.0;
    for (corner, center, start_angle) in [
        (
            viewport.left_top() - eframe::egui::vec2(outward, outward),
            pos2(viewport.left() + radius, viewport.top() + radius),
            std::f32::consts::PI,
        ),
        (
            viewport.right_top() + eframe::egui::vec2(outward, -outward),
            pos2(viewport.right() - radius, viewport.top() + radius),
            std::f32::consts::PI * 1.5,
        ),
        (
            viewport.right_bottom() + eframe::egui::vec2(outward, outward),
            pos2(viewport.right() - radius, viewport.bottom() - radius),
            0.0,
        ),
        (
            viewport.left_bottom() + eframe::egui::vec2(-outward, outward),
            pos2(viewport.left() + radius, viewport.bottom() - radius),
            std::f32::consts::PI * 0.5,
        ),
    ] {
        painter.add(EguiShape::mesh(corner_mask_mesh(
            corner,
            center,
            radius,
            start_angle,
            outside,
        )));
    }
    painter.rect_stroke(viewport, radius, border, eframe::egui::StrokeKind::Inside);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::FluidParticle;

    #[test]
    fn fluid_mesh_batches_discs_and_culls_offscreen_particles() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let camera = Camera::default();
        let diameter = 2.0 * FLUID_PARTICLE_RADIUS;
        let mut region =
            FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(diameter, diameter)).unwrap();
        for position in [
            Vec2::new(-100.0, 0.0),
            Vec2::new(100.0, 0.0),
            Vec2::new(0.0, -100.0),
            Vec2::new(0.0, 100.0),
        ] {
            region.particles.push(FluidParticle {
                position,
                velocity: Vec2::ZERO,
            });
        }

        let mesh = fluid_mesh(viewport, camera, &region);
        assert_eq!(mesh.vertices.len(), 1 + FLUID_DISC_SEGMENTS as usize);
        assert_eq!(mesh.indices.len(), 3 * FLUID_DISC_SEGMENTS as usize);
        assert_eq!(
            mesh.vertices[0].pos,
            camera.world_to_screen(viewport, region.particles[0].position)
        );
    }

    #[test]
    fn resize_guides_rotate_and_stay_outside_body() {
        let center = pos2(50.0, 50.0);
        let guide_midpoint = pos2(80.0, 70.0);
        let offset = outward_guide_offset(center, guide_midpoint);
        assert!((offset.length() - 16.0).abs() < 0.0001);
        assert!(offset.x > 0.0 && offset.y > 0.0);
        assert_eq!(
            outward_guide_offset(center, center),
            eframe::egui::vec2(0.0, 16.0)
        );

        let text_size = eframe::egui::vec2(40.0, 10.0);
        let vertical = label_offset_from_guide(eframe::egui::vec2(16.0, 0.0), text_size);
        assert_eq!(vertical, eframe::egui::vec2(40.0, 0.0));
        assert!(vertical.x - text_size.x * 0.5 >= 16.0 + 4.0);
        let horizontal = label_offset_from_guide(eframe::egui::vec2(0.0, 16.0), text_size);
        assert_eq!(horizontal, eframe::egui::vec2(0.0, 25.0));
        assert!(horizontal.y - text_size.y * 0.5 >= 16.0 + 4.0);
    }

    #[test]
    fn bottom_corner_masks_extend_beyond_canvas_edges() {
        let bottom = 220.0;
        for (corner, center, start_angle, first_arc, last_arc) in [
            (
                pos2(9.0, 221.0),
                pos2(22.0, 208.0),
                std::f32::consts::PI * 0.5,
                pos2(22.0, bottom),
                pos2(10.0, 208.0),
            ),
            (
                pos2(211.0, 221.0),
                pos2(198.0, 208.0),
                0.0,
                pos2(210.0, 208.0),
                pos2(198.0, bottom),
            ),
        ] {
            let mesh = corner_mask_mesh(corner, center, 12.0, start_angle, Color32::BLACK);
            assert!(mesh.vertices[0].pos.y > bottom);
            assert_eq!(mesh.vertices.len(), 3 * CANVAS_CORNER_SEGMENTS + 4);
            assert_eq!(mesh.indices.len(), CANVAS_CORNER_SEGMENTS * 9);
            let feather_start = CANVAS_CORNER_SEGMENTS + 2;
            assert_eq!(mesh.vertices[feather_start].color.a(), 0);
            assert_eq!(mesh.vertices[feather_start + 1].color.a(), 255);
            assert!(mesh.vertices[1].pos.distance(first_arc) < 0.0001);
            assert!(
                mesh.vertices[CANVAS_CORNER_SEGMENTS + 1]
                    .pos
                    .distance(last_arc)
                    < 0.0001
            );
        }
    }

    #[test]
    fn grid_generates_coordinates() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let grid = grid_coordinates(viewport, Camera::default());
        let (vertical, horizontal) = (grid.vertical, grid.horizontal);
        assert!(vertical.len() > 1);
        assert!(horizontal.len() > 1);
        assert!(vertical.windows(2).all(|pair| pair[0].0 < pair[1].0));
        assert!(horizontal.windows(2).all(|pair| pair[0].0 > pair[1].0));
    }

    #[test]
    fn subpixel_trace_segments_keep_continuous_mesh_geometry() {
        let mut mesh = Mesh::default();
        add_trace_segment(
            &mut mesh,
            Pos2::new(10.0, 10.0),
            Pos2::new(10.01, 10.0),
            10.0,
            Color32::RED,
            Color32::BLUE,
        );
        assert_eq!(mesh.vertices.len(), 4);
        assert_eq!(mesh.indices.len(), 6);
        let top = mesh
            .vertices
            .iter()
            .map(|vertex| vertex.pos.y)
            .fold(f32::INFINITY, f32::min);
        let bottom = mesh
            .vertices
            .iter()
            .map(|vertex| vertex.pos.y)
            .fold(f32::NEG_INFINITY, f32::max);
        assert!((bottom - top - 10.0).abs() < 0.0001);

        add_trace_segment(
            &mut mesh,
            Pos2::new(10.0, 10.0),
            Pos2::new(10.0, 10.0),
            10.0,
            Color32::RED,
            Color32::RED,
        );
        assert_eq!(mesh.vertices.len(), 4);
    }

    #[test]
    fn glue_markers_rotate_with_the_attached_body() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let camera = Camera::default();
        let rotation = std::f32::consts::FRAC_PI_2;
        let points = glue_marker_points(viewport, camera, Vec2::ZERO, rotation, 0.2);
        let expected = camera.world_to_screen(viewport, Vec2::new(0.1, -0.1));
        assert!(points[0].distance(expected) < 0.0001);
        let unrotated = glue_marker_points(viewport, camera, Vec2::ZERO, 0.0, 0.2);
        assert!(points[0].distance(unrotated[0]) > 0.1);
    }

    #[test]
    fn glue_markers_start_at_twenty_pixels_and_follow_zoom() {
        let placement_zoom = 40.0;
        let world_size = 20.0 / placement_zoom;
        assert_eq!(glue_marker_size_pixels(world_size, 40.0), 20.0);
        assert_eq!(glue_marker_size_pixels(world_size, 80.0), 40.0);
        assert_eq!(glue_marker_size_pixels(world_size, 20.0), 10.0);
        assert!((glue_marker_size_pixels(DEFAULT_GLUE_MARKER_SIZE, 165.0) - 19.8).abs() < 0.0001);
    }

    #[test]
    fn scale_uses_readable_metric_lengths() {
        assert_eq!(scale_length(60.0), 2.0);
        assert_eq!(scale_length(5.0), 20.0);
        assert!((scale_length(500.0) - 0.2).abs() < 0.0001);
        for pixels_per_meter in [5.0, 20.0, 60.0, 150.0, 500.0] {
            let pixels = scale_length(pixels_per_meter) * pixels_per_meter;
            assert!((100.0..=250.0).contains(&pixels));
        }
    }
}
