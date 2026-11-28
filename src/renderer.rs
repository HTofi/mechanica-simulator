use crate::camera::Camera;
use crate::model::{
    Body, DEFAULT_AXLE_MARKER_SIZE, DEFAULT_GLUE_MARKER_SIZE, FluidRegion, JointKind, ObjectId,
    PolygonWithHoles, Scene, Shape, Vec2, triangulate_polygon, triangulate_polygon_with_holes,
};
use crate::tools::{ResizeHandle, Tool, ToolState};
use crate::traces::{TraceSession, faded_color};
use eframe::egui::{Color32, Mesh, Painter, Pos2, Rect, Shape as EguiShape, Stroke, pos2};
use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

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
    Color32::from_rgba_premultiplied(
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

type LiquidCacheKey = ([u32; 4], [u32; 3], u32, Vec<ObjectId>, u64);

#[derive(Default)]
pub struct LiquidSurfaceCache {
    key: Option<LiquidCacheKey>,
    mesh: Option<Arc<Mesh>>,
    outlines: Vec<[Pos2; 2]>,
}

impl LiquidSurfaceCache {
    fn surface(
        &mut self,
        viewport: Rect,
        camera: Camera,
        regions: &[FluidRegion],
        particle_radius_meters: f32,
        selected: &[ObjectId],
    ) -> (Arc<Mesh>, Vec<[Pos2; 2]>) {
        let mut regions_hash = std::collections::hash_map::DefaultHasher::new();
        for region in regions {
            region.id.hash(&mut regions_hash);
            region.color.hash(&mut regions_hash);
            region.particles.len().hash(&mut regions_hash);
            for particle in &region.particles {
                particle.position.x.to_bits().hash(&mut regions_hash);
                particle.position.y.to_bits().hash(&mut regions_hash);
            }
        }
        let key = (
            [
                viewport.left().to_bits(),
                viewport.top().to_bits(),
                viewport.right().to_bits(),
                viewport.bottom().to_bits(),
            ],
            [
                camera.center.x.to_bits(),
                camera.center.y.to_bits(),
                camera.pixels_per_meter.to_bits(),
            ],
            particle_radius_meters.to_bits(),
            selected.to_vec(),
            regions_hash.finish(),
        );
        if self.key.as_ref() != Some(&key) {
            let (mesh, outlines) = fluid_mesh_with_selection(
                viewport,
                camera,
                regions,
                particle_radius_meters,
                selected,
            );
            self.key = Some(key);
            self.mesh = Some(Arc::new(mesh));
            self.outlines = outlines;
        }
        (self.mesh.as_ref().unwrap().clone(), self.outlines.clone())
    }
}

const FLUID_ISO_LEVEL: f32 = 0.35;

fn fluid_field_scale(camera: Camera, particle_radius_meters: f32) -> (f32, f32, f32) {
    let particle_radius = (particle_radius_meters * camera.pixels_per_meter).max(0.25);
    let cell_size = (particle_radius * 0.5).max(2.5);
    let kernel_radius = (particle_radius * 4.0).max(cell_size * 2.0);
    (particle_radius, cell_size, kernel_radius)
}

fn fluid_influence_at(
    viewport: Rect,
    camera: Camera,
    region: &FluidRegion,
    point: Pos2,
    kernel_radius: f32,
) -> f32 {
    let kernel_squared = kernel_radius * kernel_radius;
    let mut field = 0.0_f32;
    for particle in &region.particles {
        let center = camera.world_to_screen(viewport, particle.position);
        let distance_squared = center.distance_sq(point);
        if distance_squared < kernel_squared {
            field += (1.0 - distance_squared / kernel_squared).powi(3);
        }
    }
    field
}

pub fn liquid_at_point(
    viewport: Rect,
    camera: Camera,
    regions: &[FluidRegion],
    particle_radius_meters: f32,
    world: Vec2,
) -> Option<ObjectId> {
    let point = camera.world_to_screen(viewport, world);
    if !viewport.contains(point) {
        return None;
    }
    let (_, _, kernel_radius) = fluid_field_scale(camera, particle_radius_meters);
    let mut total = 0.0;
    let mut strongest = f32::NEG_INFINITY;
    let mut selected = None;
    for region in regions {
        let field = fluid_influence_at(viewport, camera, region, point, kernel_radius);
        total += field;
        if field >= strongest {
            strongest = field;
            selected = Some(region.id);
        }
    }
    if total < FLUID_ISO_LEVEL {
        None
    } else {
        selected
    }
}

fn append_fluid_contour(mesh: &mut Mesh, points: [Pos2; 3], values: [f32; 3], color: Color32) {
    let mut polygon = [Pos2::ZERO; 4];
    let mut count = 0;
    for edge in 0..3 {
        let next = (edge + 1) % 3;
        let inside = values[edge] >= FLUID_ISO_LEVEL;
        let next_inside = values[next] >= FLUID_ISO_LEVEL;
        if inside {
            polygon[count] = points[edge];
            count += 1;
        }
        if inside != next_inside {
            let amount = (FLUID_ISO_LEVEL - values[edge]) / (values[next] - values[edge]);
            polygon[count] = points[edge] + (points[next] - points[edge]) * amount;
            count += 1;
        }
    }
    if count < 3 {
        return;
    }
    let base = mesh.vertices.len() as u32;
    for point in &polygon[..count] {
        mesh.colored_vertex(*point, color);
    }
    for index in 1..count as u32 - 1 {
        mesh.add_triangle(base, base + index, base + index + 1);
    }
}

fn append_clipped_material_contour(
    mesh: &mut Mesh,
    points: [Pos2; 3],
    values: [f32; 3],
    interface: [f32; 3],
    sign: f32,
    color: Color32,
) {
    let mut polygon = Vec::with_capacity(4);
    for edge in 0..3 {
        let next = (edge + 1) % 3;
        let inside = interface[edge] * sign >= 0.0;
        let next_inside = interface[next] * sign >= 0.0;
        if inside {
            polygon.push((points[edge], values[edge]));
        }
        if inside != next_inside {
            let amount = interface[edge] / (interface[edge] - interface[next]);
            polygon.push((
                points[edge] + (points[next] - points[edge]) * amount,
                values[edge] + (values[next] - values[edge]) * amount,
            ));
        }
    }
    for index in 1..polygon.len().saturating_sub(1) {
        append_fluid_contour(
            mesh,
            [polygon[0].0, polygon[index].0, polygon[index + 1].0],
            [polygon[0].1, polygon[index].1, polygon[index + 1].1],
            color,
        );
    }
}

fn append_multi_material_contour(
    meshes: &mut [Mesh],
    points: [Pos2; 3],
    values: [f32; 3],
    region_values: &[[f32; 3]],
    colors: &[Color32],
) {
    for (region_index, color) in colors.iter().enumerate() {
        let interface: [f32; 3] = std::array::from_fn(|corner| {
            let strongest_competitor = region_values
                .iter()
                .enumerate()
                .filter(|(index, _)| *index != region_index)
                .map(|(_, values)| values[corner])
                .fold(0.0, f32::max);
            region_values[region_index][corner] - strongest_competitor
        });
        if interface.iter().all(|value| *value >= 0.0) {
            append_fluid_contour(&mut meshes[region_index], points, values, *color);
        } else if interface.iter().any(|value| *value >= 0.0) {
            append_clipped_material_contour(
                &mut meshes[region_index],
                points,
                values,
                interface,
                1.0,
                *color,
            );
        }
    }
}

fn append_liquid_outline(
    outlines: &mut Vec<[Pos2; 2]>,
    points: [Pos2; 3],
    values: [f32; 3],
    region_values: &[[f32; 3]],
    regions: &[FluidRegion],
    selected: &[ObjectId],
) {
    for (region_index, region) in regions.iter().enumerate() {
        if !selected.contains(&region.id) {
            continue;
        }
        let interface: [f32; 3] = std::array::from_fn(|corner| {
            let strongest_competitor = region_values
                .iter()
                .enumerate()
                .filter(|(index, _)| *index != region_index)
                .map(|(_, values)| values[corner])
                .fold(0.0, f32::max);
            region_values[region_index][corner] - strongest_competitor
        });
        let mut crossings = Vec::with_capacity(2);
        for edge in 0..3 {
            let next = (edge + 1) % 3;
            let inside = values[edge] >= FLUID_ISO_LEVEL;
            let next_inside = values[next] >= FLUID_ISO_LEVEL;
            if inside == next_inside {
                continue;
            }
            let amount = (FLUID_ISO_LEVEL - values[edge]) / (values[next] - values[edge]);
            crossings.push((
                points[edge] + (points[next] - points[edge]) * amount,
                interface[edge] + (interface[next] - interface[edge]) * amount,
            ));
        }
        if crossings.len() == 2 {
            let (mut start, start_interface) = crossings[0];
            let (mut end, end_interface) = crossings[1];
            if start_interface >= 0.0 || end_interface >= 0.0 {
                if start_interface < 0.0 {
                    let amount = start_interface / (start_interface - end_interface);
                    start = start + (end - start) * amount;
                } else if end_interface < 0.0 {
                    let amount = end_interface / (end_interface - start_interface);
                    end = end + (start - end) * amount;
                }
                outlines.push([start, end]);
            }
        }

        let mut material_crossings = Vec::with_capacity(2);
        for edge in 0..3 {
            let next = (edge + 1) % 3;
            let visible = interface[edge] >= 0.0;
            let next_visible = interface[next] >= 0.0;
            if visible == next_visible {
                continue;
            }
            let amount = interface[edge] / (interface[edge] - interface[next]);
            material_crossings.push((
                points[edge] + (points[next] - points[edge]) * amount,
                values[edge] + (values[next] - values[edge]) * amount,
            ));
        }
        if material_crossings.len() == 2 {
            let (mut start, start_field) = material_crossings[0];
            let (mut end, end_field) = material_crossings[1];
            if start_field >= FLUID_ISO_LEVEL || end_field >= FLUID_ISO_LEVEL {
                if start_field < FLUID_ISO_LEVEL {
                    let amount = (FLUID_ISO_LEVEL - start_field) / (end_field - start_field);
                    start = start + (end - start) * amount;
                } else if end_field < FLUID_ISO_LEVEL {
                    let amount = (FLUID_ISO_LEVEL - end_field) / (start_field - end_field);
                    end = end + (start - end) * amount;
                }
                outlines.push([start, end]);
            }
        }
    }
}
#[cfg(test)]
fn fluid_mesh(
    viewport: Rect,
    camera: Camera,
    regions: &[FluidRegion],
    particle_radius_meters: f32,
) -> Mesh {
    fluid_mesh_with_selection(viewport, camera, regions, particle_radius_meters, &[]).0
}

fn fluid_mesh_with_selection(
    viewport: Rect,
    camera: Camera,
    regions: &[FluidRegion],
    particle_radius_meters: f32,
    selected: &[ObjectId],
) -> (Mesh, Vec<[Pos2; 2]>) {
    if regions.iter().all(|region| region.particles.is_empty()) {
        return (Mesh::default(), Vec::new());
    }
    let (_, cell_size, kernel_radius) = fluid_field_scale(camera, particle_radius_meters);
    let min_x = viewport.left() - kernel_radius;
    let min_y = viewport.top() - kernel_radius;
    let columns = ((viewport.width() + 2.0 * kernel_radius) / cell_size).ceil() as usize + 1;
    let rows = ((viewport.height() + 2.0 * kernel_radius) / cell_size).ceil() as usize + 1;
    let mut field = vec![0.0_f32; columns * rows];
    let mut region_fields = vec![vec![0.0_f32; columns * rows]; regions.len()];
    let kernel_squared = kernel_radius * kernel_radius;

    for (region_index, region) in regions.iter().enumerate() {
        for particle in &region.particles {
            let center = camera.world_to_screen(viewport, particle.position);
            if !center.x.is_finite()
                || !center.y.is_finite()
                || center.x + kernel_radius < viewport.left()
                || center.x - kernel_radius > viewport.right()
                || center.y + kernel_radius < viewport.top()
                || center.y - kernel_radius > viewport.bottom()
            {
                continue;
            }
            let min_column = ((center.x - kernel_radius - min_x) / cell_size).floor() as isize;
            let max_column = ((center.x + kernel_radius - min_x) / cell_size).ceil() as isize;
            let min_row = ((center.y - kernel_radius - min_y) / cell_size).floor() as isize;
            let max_row = ((center.y + kernel_radius - min_y) / cell_size).ceil() as isize;
            for row in min_row.max(0)..=max_row.min(rows as isize - 1) {
                let y = min_y + row as f32 * cell_size;
                for column in min_column.max(0)..=max_column.min(columns as isize - 1) {
                    let x = min_x + column as f32 * cell_size;
                    let distance_squared = (x - center.x).powi(2) + (y - center.y).powi(2);
                    if distance_squared < kernel_squared {
                        let influence = (1.0 - distance_squared / kernel_squared).powi(3);
                        let index = row as usize * columns + column as usize;
                        field[index] += influence;
                        region_fields[region_index][index] += influence;
                    }
                }
            }
        }
    }

    let colors: Vec<_> = regions
        .iter()
        .map(|region| {
            Color32::from_rgba_unmultiplied(
                region.color[0],
                region.color[1],
                region.color[2],
                region.color[3],
            )
        })
        .collect();
    let mut region_meshes = vec![Mesh::default(); regions.len()];
    let mut outlines = Vec::new();
    for row in 0..rows - 1 {
        for column in 0..columns - 1 {
            let top_left = row * columns + column;
            let top_right = top_left + 1;
            let bottom_left = top_left + columns;
            let bottom_right = bottom_left + 1;
            let values = [
                field[top_left],
                field[top_right],
                field[bottom_right],
                field[bottom_left],
            ];
            if values.iter().all(|value| *value < FLUID_ISO_LEVEL) {
                continue;
            }
            let x = min_x + column as f32 * cell_size;
            let y = min_y + row as f32 * cell_size;
            let points = [
                pos2(x, y),
                pos2(x + cell_size, y),
                pos2(x + cell_size, y + cell_size),
                pos2(x, y + cell_size),
            ];
            let first_values: Vec<_> = region_fields
                .iter()
                .map(|field| [field[top_left], field[top_right], field[bottom_right]])
                .collect();
            append_multi_material_contour(
                &mut region_meshes,
                [points[0], points[1], points[2]],
                [values[0], values[1], values[2]],
                &first_values,
                &colors,
            );
            append_liquid_outline(
                &mut outlines,
                [points[0], points[1], points[2]],
                [values[0], values[1], values[2]],
                &first_values,
                regions,
                selected,
            );
            let second_values: Vec<_> = region_fields
                .iter()
                .map(|field| [field[top_left], field[bottom_right], field[bottom_left]])
                .collect();
            append_multi_material_contour(
                &mut region_meshes,
                [points[0], points[2], points[3]],
                [values[0], values[2], values[3]],
                &second_values,
                &colors,
            );
            append_liquid_outline(
                &mut outlines,
                [points[0], points[2], points[3]],
                [values[0], values[2], values[3]],
                &second_values,
                regions,
                selected,
            );
        }
    }
    let mut mesh = Mesh::default();
    for region_mesh in region_meshes {
        let base = mesh.vertices.len() as u32;
        mesh.vertices.extend(region_mesh.vertices);
        mesh.indices
            .extend(region_mesh.indices.into_iter().map(|index| base + index));
    }
    (mesh, outlines)
}

pub fn draw_scene(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    scene: &Scene,
    trails: TrailView<'_>,
    selected: &[ObjectId],
    liquid_cache: Option<&mut LiquidSurfaceCache>,
) {
    if let Some(radius) = scene.kill_radius {
        painter.circle_stroke(
            camera.world_to_screen(viewport, Vec2::ZERO),
            radius * camera.pixels_per_meter,
            Stroke::new(1.5, Color32::from_rgb(91, 73, 71)),
        );
    }
    let (mesh, liquid_outlines) = if let Some(cache) = liquid_cache {
        cache.surface(
            viewport,
            camera,
            &scene.fluids,
            scene.fluid_particle_radius,
            selected,
        )
    } else {
        let (mesh, outlines) = fluid_mesh_with_selection(
            viewport,
            camera,
            &scene.fluids,
            scene.fluid_particle_radius,
            selected,
        );
        (Arc::new(mesh), outlines)
    };
    if !mesh.indices.is_empty() {
        painter.add(EguiShape::mesh(mesh));
    }
    for segment in liquid_outlines {
        painter.line_segment(segment, Stroke::new(2.0, SELECTED));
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
        Shape::MultiPolygon { polygons } => {
            for polygon in polygons {
                draw_polygon_with_holes(painter, viewport, camera, body, polygon, color, stroke);
            }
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

fn draw_polygon_with_holes(
    painter: &Painter,
    viewport: Rect,
    camera: Camera,
    body: &Body,
    polygon: &PolygonWithHoles,
    color: Color32,
    stroke: Stroke,
) {
    if let Some((vertices, triangles)) = triangulate_polygon_with_holes(polygon) {
        let points: Vec<_> = vertices
            .iter()
            .map(|point| camera.world_to_screen(viewport, body.world_point(*point)))
            .collect();
        let mut mesh = Mesh::default();
        for point in &points {
            mesh.colored_vertex(*point, color);
        }
        for [a, b, c] in triangles {
            mesh.add_triangle(a, b, c);
        }
        painter.add(EguiShape::mesh(mesh));
    }
    for ring in std::iter::once(&polygon.vertices).chain(polygon.holes.iter()) {
        let points: Vec<_> = ring
            .iter()
            .map(|point| camera.world_to_screen(viewport, body.world_point(*point)))
            .collect();
        painter.add(EguiShape::closed_line(points, stroke));
    }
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

pub fn draw_grid(painter: &Painter, viewport: Rect, camera: Camera) {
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
    use crate::model::{FLUID_PARTICLE_RADIUS, FluidParticle};

    fn append_test_material_contour(
        mesh: &mut Mesh,
        points: [Pos2; 3],
        values: [f32; 3],
        region_values: &[[f32; 3]],
        colors: &[Color32],
    ) {
        let mut meshes = vec![Mesh::default(); colors.len()];
        append_multi_material_contour(&mut meshes, points, values, region_values, colors);
        for part in meshes {
            let base = mesh.vertices.len() as u32;
            mesh.vertices.extend(part.vertices);
            mesh.indices
                .extend(part.indices.into_iter().map(|index| base + index));
        }
    }

    #[test]
    fn liquid_surface_cache_reuses_and_invalidates_mesh() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(400.0, 300.0));
        let camera = Camera::from(crate::model::CameraState {
            center: Vec2::ZERO,
            pixels_per_meter: 100.0,
        });
        let mut regions = [FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(0.4, 0.4)).unwrap()];
        let mut cache = LiquidSurfaceCache::default();
        let (first, _) = cache.surface(viewport, camera, &regions, 0.08, &[]);
        let (second, _) = cache.surface(viewport, camera, &regions, 0.08, &[]);
        assert!(Arc::ptr_eq(&first, &second));

        regions[0].particles[0].position.x += 0.1;
        let (moved, _) = cache.surface(viewport, camera, &regions, 0.08, &[]);
        assert!(!Arc::ptr_eq(&first, &moved));
        let (selected, _) = cache.surface(viewport, camera, &regions, 0.08, &[1]);
        assert!(!Arc::ptr_eq(&moved, &selected));
    }

    #[test]
    fn liquid_outline_ignores_fully_interior_triangles() {
        let region = FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(0.16, 0.16)).unwrap();
        let regions = [region];
        let points = [pos2(0.0, 0.0), pos2(10.0, 0.0), pos2(0.0, 10.0)];
        let mut outlines = Vec::new();
        append_liquid_outline(&mut outlines, points, [1.0; 3], &[[1.0; 3]], &regions, &[1]);
        assert!(outlines.is_empty());

        append_liquid_outline(
            &mut outlines,
            points,
            [0.0, 1.0, 1.0],
            &[[0.0, 1.0, 1.0]],
            &regions,
            &[1],
        );
        assert_eq!(outlines.len(), 1);
    }

    #[test]
    fn liquid_outline_includes_two_liquid_material_interfaces() {
        let regions = [
            FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(0.16, 0.16)).unwrap(),
            FluidRegion::from_rect(2, Vec2::ZERO, Vec2::new(0.16, 0.16)).unwrap(),
        ];
        let points = [pos2(0.0, 0.0), pos2(10.0, 0.0), pos2(0.0, 10.0)];
        let mut outlines = Vec::new();
        append_liquid_outline(
            &mut outlines,
            points,
            [1.0; 3],
            &[[1.0, 0.0, 1.0], [0.0, 1.0, 0.0]],
            &regions,
            &[1],
        );

        assert_eq!(outlines, vec![[pos2(5.0, 0.0), pos2(5.0, 5.0)]]);
    }

    #[test]
    fn liquid_hit_testing_covers_the_mesh_and_selection_only_adds_its_boundary() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(400.0, 300.0));
        let camera = Camera::from(crate::model::CameraState {
            center: Vec2::ZERO,
            pixels_per_meter: 100.0,
        });
        let mut region = FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(0.16, 0.16)).unwrap();
        region.particles = vec![
            FluidParticle {
                position: Vec2::new(-0.12, 0.0),
                velocity: Vec2::ZERO,
            },
            FluidParticle {
                position: Vec2::new(0.12, 0.0),
                velocity: Vec2::ZERO,
            },
        ];
        let regions = [region];
        let mesh = fluid_mesh(viewport, camera, &regions, 0.08);
        assert!(!mesh.indices.is_empty());
        assert_eq!(
            liquid_at_point(viewport, camera, &regions, 0.08, Vec2::ZERO),
            Some(1)
        );
        assert_eq!(
            liquid_at_point(viewport, camera, &regions, 0.08, Vec2::new(3.0, 0.0)),
            None
        );

        let (highlighted, outlines) =
            fluid_mesh_with_selection(viewport, camera, &regions, 0.08, &[1]);
        assert!(!outlines.is_empty());
        assert_eq!(mesh.vertices[0].color, highlighted.vertices[0].color);
    }

    #[test]
    fn fluid_mesh_builds_continuous_surface_and_culls_offscreen_particles() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let camera = Camera::default();
        let diameter = 2.0 * FLUID_PARTICLE_RADIUS;
        let mut region =
            FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(diameter, diameter)).unwrap();
        region.particles.push(FluidParticle {
            position: Vec2::new(diameter * 0.5, 0.0),
            velocity: Vec2::ZERO,
        });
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

        let mesh = fluid_mesh(
            viewport,
            camera,
            std::slice::from_ref(&region),
            FLUID_PARTICLE_RADIUS,
        );
        assert!(!mesh.indices.is_empty());
        assert_eq!(mesh.indices.len() % 3, 0);
        let expected = Color32::from_rgba_unmultiplied(
            region.color[0],
            region.color[1],
            region.color[2],
            region.color[3],
        );
        assert!(mesh.vertices.iter().all(|vertex| {
            vertex.color.r().abs_diff(expected.r()) <= 2
                && vertex.color.g().abs_diff(expected.g()) <= 2
                && vertex.color.b().abs_diff(expected.b()) <= 2
                && vertex.color.a().abs_diff(expected.a()) <= 2
        }));

        region.particles.retain(|particle| {
            particle.position.x.abs() > 50.0 || particle.position.y.abs() > 50.0
        });
        assert!(
            fluid_mesh(
                viewport,
                camera,
                std::slice::from_ref(&region),
                FLUID_PARTICLE_RADIUS
            )
            .indices
            .is_empty()
        );
    }

    #[test]
    fn fluid_surface_persists_at_high_zoom() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let camera = Camera::from(crate::model::CameraState {
            center: Vec2::ZERO,
            pixels_per_meter: 5000.0,
        });
        let diameter = 2.0 * FLUID_PARTICLE_RADIUS;
        let mut region =
            FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(diameter, diameter)).unwrap();
        region.particles[0].position = Vec2::new(0.15, 0.0);

        let mesh = fluid_mesh(
            viewport,
            camera,
            std::slice::from_ref(&region),
            FLUID_PARTICLE_RADIUS,
        );
        assert!(!mesh.indices.is_empty());
    }

    #[test]
    fn fluid_regions_share_a_surface_with_sharp_colors() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let camera = Camera::default();
        let diameter = 2.0 * FLUID_PARTICLE_RADIUS;
        let mut first =
            FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(diameter, diameter)).unwrap();
        first.color = [255, 0, 0, 255];
        let mut second =
            FluidRegion::from_rect(2, Vec2::ZERO, Vec2::new(diameter, diameter)).unwrap();
        second.color = [0, 0, 255, 255];
        second.particles[0].position.x += diameter * 2.5;
        let midpoint = camera.world_to_screen(
            viewport,
            (first.particles[0].position + second.particles[0].position) * 0.5,
        );

        let mesh = fluid_mesh(viewport, camera, &[first, second], FLUID_PARTICLE_RADIUS);
        assert!(!mesh.indices.is_empty());
        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.pos.distance(midpoint) < 10.0),
            "no surface near the fluid interface"
        );
        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.color == Color32::RED)
        );
        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.color == Color32::BLUE)
        );
        let (triangles, _) = mesh.indices.as_chunks::<3>();
        for triangle in triangles {
            let first = mesh.vertices[triangle[0] as usize].color;
            assert!(
                triangle
                    .iter()
                    .all(|index| mesh.vertices[*index as usize].color == first)
            );
        }
    }

    #[test]
    fn fluid_material_boundary_is_interpolated() {
        let mut mesh = Mesh::default();
        append_test_material_contour(
            &mut mesh,
            [pos2(0.0, 0.0), pos2(10.0, 0.0), pos2(0.0, 10.0)],
            [1.0; 3],
            &[[1.0, 0.0, 1.0], [0.0, 1.0, 0.0]],
            &[Color32::RED, Color32::BLUE],
        );

        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.color == Color32::RED)
        );
        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.color == Color32::BLUE)
        );
        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.pos == pos2(5.0, 0.0))
        );
        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.pos == pos2(5.0, 5.0))
        );
        let (triangles, _) = mesh.indices.as_chunks::<3>();
        for triangle in triangles {
            let first = mesh.vertices[triangle[0] as usize].color;
            assert!(
                triangle
                    .iter()
                    .all(|index| mesh.vertices[*index as usize].color == first)
            );
        }
    }

    #[test]
    fn three_fluid_materials_have_interpolated_sharp_boundaries() {
        let mut mesh = Mesh::default();
        append_test_material_contour(
            &mut mesh,
            [pos2(0.0, 0.0), pos2(10.0, 0.0), pos2(0.0, 10.0)],
            [1.0; 3],
            &[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            &[Color32::RED, Color32::GREEN, Color32::BLUE],
        );

        for color in [Color32::RED, Color32::GREEN, Color32::BLUE] {
            assert!(mesh.vertices.iter().any(|vertex| vertex.color == color));
        }
        for point in [pos2(5.0, 0.0), pos2(5.0, 5.0), pos2(0.0, 5.0)] {
            assert!(mesh.vertices.iter().any(|vertex| vertex.pos == point));
        }
        let (triangles, _) = mesh.indices.as_chunks::<3>();
        for triangle in triangles {
            let first = mesh.vertices[triangle[0] as usize].color;
            assert!(
                triangle
                    .iter()
                    .all(|index| mesh.vertices[*index as usize].color == first)
            );
        }
    }

    #[test]
    fn fluid_surface_reaches_beyond_particle_discs() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let camera = Camera::default();
        let diameter = 2.0 * FLUID_PARTICLE_RADIUS;
        let region = FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(diameter, diameter)).unwrap();
        let center = camera.world_to_screen(viewport, region.particles[0].position);
        let radius = FLUID_PARTICLE_RADIUS * camera.pixels_per_meter;

        let mesh = fluid_mesh(
            viewport,
            camera,
            std::slice::from_ref(&region),
            FLUID_PARTICLE_RADIUS,
        );
        assert!(
            mesh.vertices
                .iter()
                .any(|vertex| vertex.pos.distance(center) > 2.0 * radius)
        );
    }

    #[test]
    fn fluid_contour_interpolates_triangle_edges() {
        let mut mesh = Mesh::default();
        append_fluid_contour(
            &mut mesh,
            [pos2(0.0, 0.0), pos2(10.0, 0.0), pos2(0.0, 10.0)],
            [1.0, 0.0, 0.0],
            Color32::WHITE,
        );

        assert_eq!(mesh.indices, vec![0, 1, 2]);
        assert_eq!(mesh.vertices.len(), 3);
        assert_eq!(mesh.vertices[0].pos, pos2(0.0, 0.0));
        assert_eq!(mesh.vertices[1].pos, pos2(6.5, 0.0));
        assert_eq!(mesh.vertices[2].pos, pos2(0.0, 6.5));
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
