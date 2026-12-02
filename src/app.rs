use crate::camera::Camera;
use crate::commands::History;
use crate::examples;
use crate::model::{
    Body, DEFAULT_TRACER_DURATION, DEFAULT_TRACER_STROKE_WIDTH, FluidRegion, Joint, JointKind,
    MAX_FLUID_PARTICLES, ObjectId, Scene, Shape, Tracer, Vec2, polygon_centroid, signed_area,
};
use crate::physics::{MouseDrag, Physics, SimulationClock};
use crate::plotting::{self, PlotSession};
use crate::renderer;
use crate::scene_io;
use crate::tools::{Endpoint, ResizeHandle, Tool, ToolState};
use crate::traces::{self, TraceSession};
use crate::ui::{inspector, plot};
use eframe::egui::{
    self, Color32, ComboBox, Key, PointerButton, Pos2, Rect, RichText, Sense, Ui, ViewportCommand,
};
use std::collections::HashMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};

struct DragState {
    body: ObjectId,
    offset: Vec2,
    local_anchor: Vec2,
    running: bool,
    group: Vec<ObjectId>,
    recorded: bool,
}

struct SelectionDrag {
    start: Vec2,
    current: Vec2,
    dragged: bool,
}

#[derive(Clone, Copy)]
enum ResizeInteraction {
    Scale(ResizeHandle),
    Rotate,
}

struct ResizeDrag {
    body: ObjectId,
    interaction: ResizeInteraction,
    last_world: Vec2,
    start_rotation: f32,
    recorded: bool,
}

#[derive(Clone)]
enum PendingAction {
    New,
    Open,
    Replace(Box<Scene>),
}

pub struct SandboxApp {
    scene: Scene,
    physics: Physics,
    history: History,
    plots: HashMap<ObjectId, PlotSession>,
    traces: HashMap<ObjectId, TraceSession>,
    liquid_cache: renderer::LiquidSurfaceCache,
    preferred_solver_iterations: u32,
    preferred_substeps: u32,
    preferred_length_unit: f32,
    preferred_internal_pgs_iterations: u32,
    preferred_internal_stabilization_iterations: u32,
    preferred_max_ccd_substeps: u32,
    preferred_prediction_distance: f32,
    preferred_allowed_linear_error: f32,
    preferred_fluid_particle_radius: f32,
    preferred_fluid_boundary_force_coefficient: f32,
    preferred_fluid_min_pressure_iterations: u32,
    preferred_fluid_max_pressure_iterations: u32,
    preferred_fluid_max_density_error: f32,
    preferred_fluid_min_divergence_iterations: u32,
    preferred_fluid_max_divergence_iterations: u32,
    preferred_fluid_max_divergence_error: f32,
    liquid_threads: u32,
    camera: Camera,
    tool: Tool,
    tool_state: ToolState,
    selected: Vec<ObjectId>,
    drag: Option<DragState>,
    selection_drag: Option<SelectionDrag>,
    resize_drag: Option<ResizeDrag>,
    experiment: Option<Scene>,
    running: bool,
    speed: f32,
    clock: SimulationClock,
    current_file: Option<PathBuf>,
    dirty: bool,
    status: String,
    show_grid: bool,
    snap: bool,
    show_inspector: bool,
    inspector_width: f32,
    inspector_drag_edit: bool,
    font_size: f32,
    font_size_draft: f32,
    button_color: [u8; 4],
    button_color_draft: [u8; 4],
    normal_window_size: [f32; 2],
    window_maximized: bool,
    show_settings: bool,
    show_help: bool,
    pending: Option<PendingAction>,
    last_frame: Instant,
    last_recovery: Instant,
    last_title: String,
    fps: f32,
}

impl SandboxApp {
    pub fn new(context: &eframe::CreationContext<'_>) -> Self {
        let preferences = scene_io::load_preferences();
        Self::apply_button_color(&context.egui_ctx, preferences.button_color);
        let font_size = preferences.font_size;
        Self::apply_font_size(&context.egui_ctx, font_size);
        let recovered = scene_io::load_recovery();
        let mut scene = recovered.clone().unwrap_or_else(examples::starter);
        if recovered.is_none() {
            scene.solver_iterations = preferences.solver_iterations;
            scene.substeps = preferences.substeps;
            scene.length_unit = preferences.length_unit;
            scene.num_internal_pgs_iterations = preferences.num_internal_pgs_iterations;
            scene.num_internal_stabilization_iterations =
                preferences.num_internal_stabilization_iterations;
            scene.max_ccd_substeps = preferences.max_ccd_substeps;
            scene.normalized_prediction_distance = preferences.normalized_prediction_distance;
            scene.normalized_allowed_linear_error = preferences.normalized_allowed_linear_error;
            scene.fluid_particle_radius = preferences.fluid_particle_radius;
            scene.fluid_boundary_force_coefficient = preferences.fluid_boundary_force_coefficient;
            scene.fluid_min_pressure_iterations = preferences.fluid_min_pressure_iterations;
            scene.fluid_max_pressure_iterations = preferences.fluid_max_pressure_iterations;
            scene.fluid_max_density_error = preferences.fluid_max_density_error;
            scene.fluid_min_divergence_iterations = preferences.fluid_min_divergence_iterations;
            scene.fluid_max_divergence_iterations = preferences.fluid_max_divergence_iterations;
            scene.fluid_max_divergence_error = preferences.fluid_max_divergence_error;
        }
        let mut physics = Physics::new(&scene);
        physics.set_liquid_threads(preferences.liquid_threads);
        let camera = scene.camera.map(Camera::from).unwrap_or_default();
        let mut traces = HashMap::new();
        traces::reset_traces(&mut traces, &scene, &physics, 0.0);
        Self {
            scene,
            physics,
            history: History::default(),
            plots: HashMap::new(),
            traces,
            liquid_cache: renderer::LiquidSurfaceCache::default(),
            preferred_solver_iterations: preferences.solver_iterations,
            preferred_substeps: preferences.substeps,
            preferred_length_unit: preferences.length_unit,
            preferred_internal_pgs_iterations: preferences.num_internal_pgs_iterations,
            preferred_internal_stabilization_iterations: preferences
                .num_internal_stabilization_iterations,
            preferred_max_ccd_substeps: preferences.max_ccd_substeps,
            preferred_prediction_distance: preferences.normalized_prediction_distance,
            preferred_allowed_linear_error: preferences.normalized_allowed_linear_error,
            preferred_fluid_particle_radius: preferences.fluid_particle_radius,
            preferred_fluid_boundary_force_coefficient: preferences
                .fluid_boundary_force_coefficient,
            preferred_fluid_min_pressure_iterations: preferences.fluid_min_pressure_iterations,
            preferred_fluid_max_pressure_iterations: preferences.fluid_max_pressure_iterations,
            preferred_fluid_max_density_error: preferences.fluid_max_density_error,
            preferred_fluid_min_divergence_iterations: preferences.fluid_min_divergence_iterations,
            preferred_fluid_max_divergence_iterations: preferences.fluid_max_divergence_iterations,
            preferred_fluid_max_divergence_error: preferences.fluid_max_divergence_error,
            liquid_threads: preferences.liquid_threads,
            camera,
            tool: Tool::Select,
            tool_state: ToolState::default(),
            selected: Vec::new(),
            drag: None,
            selection_drag: None,
            resize_drag: None,
            experiment: None,
            running: false,
            speed: 1.0,
            clock: SimulationClock::default(),
            current_file: None,
            dirty: recovered.is_some(),
            status: if recovered.is_some() {
                "Recovered an unsaved scene. Save it to keep a named copy.".into()
            } else {
                "Draw something, then press Play. Choose a tool to see its hint.".into()
            },
            show_grid: preferences.show_grid,
            snap: preferences.snap,
            show_inspector: true,
            inspector_width: preferences.inspector_width,
            inspector_drag_edit: false,
            font_size,
            font_size_draft: font_size,
            button_color: preferences.button_color,
            button_color_draft: preferences.button_color,
            normal_window_size: preferences.window_size,
            window_maximized: preferences.maximized,
            show_settings: false,
            show_help: false,
            pending: None,
            last_frame: Instant::now(),
            last_recovery: Instant::now(),
            last_title: String::new(),
            fps: 60.0,
        }
    }

    fn apply_font_size(context: &egui::Context, size: f32) {
        let defaults = egui::Style::default();
        context.all_styles_mut(|style| {
            for (name, font) in &mut style.text_styles {
                if let Some(default) = defaults.text_styles.get(name) {
                    font.size = default.size * size / 14.0;
                }
            }
        });
    }

    fn button_shade(color: [u8; 4], brightness: f32) -> Color32 {
        let mut hsva: egui::epaint::Hsva =
            Color32::from_rgba_unmultiplied(color[0], color[1], color[2], color[3]).into();
        hsva.v = (hsva.v * brightness).min(1.0);
        hsva.a = 1.0;
        hsva.into()
    }

    fn apply_button_color(context: &egui::Context, color: [u8; 4]) {
        let mut visuals = egui::Visuals::dark();
        visuals.widgets.inactive.weak_bg_fill = Self::button_shade(color, 1.0);
        visuals.widgets.hovered.weak_bg_fill = Self::button_shade(color, 1.2);
        visuals.widgets.active.weak_bg_fill = Self::button_shade(color, 1.4);
        visuals.widgets.open.weak_bg_fill = Self::button_shade(color, 1.1);
        for widget in [
            &mut visuals.widgets.inactive,
            &mut visuals.widgets.hovered,
            &mut visuals.widgets.active,
            &mut visuals.widgets.open,
        ] {
            widget.bg_stroke = egui::Stroke::new(1.0, Self::button_shade(color, 1.7));
        }
        visuals.selection.bg_fill = Self::button_shade(color, 1.3);
        context.set_visuals(visuals);
    }

    fn save_preferences(&mut self) {
        let preferences = scene_io::Preferences {
            font_size: self.font_size,
            inspector_width: self.inspector_width,
            window_size: self.normal_window_size,
            maximized: self.window_maximized,
            button_color: self.button_color,
            show_grid: self.show_grid,
            snap: self.snap,
            solver_iterations: self.preferred_solver_iterations,
            substeps: self.preferred_substeps,
            length_unit: self.preferred_length_unit,
            num_internal_pgs_iterations: self.preferred_internal_pgs_iterations,
            num_internal_stabilization_iterations: self.preferred_internal_stabilization_iterations,
            max_ccd_substeps: self.preferred_max_ccd_substeps,
            normalized_prediction_distance: self.preferred_prediction_distance,
            normalized_allowed_linear_error: self.preferred_allowed_linear_error,
            fluid_particle_radius: self.preferred_fluid_particle_radius,
            fluid_boundary_force_coefficient: self.preferred_fluid_boundary_force_coefficient,
            fluid_min_pressure_iterations: self.preferred_fluid_min_pressure_iterations,
            fluid_max_pressure_iterations: self.preferred_fluid_max_pressure_iterations,
            fluid_max_density_error: self.preferred_fluid_max_density_error,
            fluid_min_divergence_iterations: self.preferred_fluid_min_divergence_iterations,
            fluid_max_divergence_iterations: self.preferred_fluid_max_divergence_iterations,
            fluid_max_divergence_error: self.preferred_fluid_max_divergence_error,
            liquid_threads: self.liquid_threads,
        };
        if let Err(error) = scene_io::save_preferences(&preferences) {
            self.status = error;
        }
    }

    fn set_scene(&mut self, scene: Scene) {
        self.camera = scene.camera.map(Camera::from).unwrap_or_default();
        self.scene = scene;
        self.physics = Physics::new(&self.scene);
        self.history.clear();
        self.plots.clear();
        traces::reset_traces(&mut self.traces, &self.scene, &self.physics, 0.0);
        self.selected.clear();
        self.drag = None;
        self.selection_drag = None;
        self.resize_drag = None;
        self.inspector_drag_edit = false;
        self.experiment = None;
        self.running = false;
        self.clock.reset();
        self.tool_state.clear();
        self.dirty = false;
        self.current_file = None;
    }

    fn request_action(&mut self, action: PendingAction) {
        if self.dirty {
            self.pending = Some(action);
        } else {
            self.perform_action(action);
        }
    }

    fn perform_action(&mut self, action: PendingAction) {
        match action {
            PendingAction::New => {
                let mut scene = examples::blank();
                scene.solver_iterations = self.preferred_solver_iterations;
                scene.substeps = self.preferred_substeps;
                scene.length_unit = self.preferred_length_unit;
                scene.num_internal_pgs_iterations = self.preferred_internal_pgs_iterations;
                scene.num_internal_stabilization_iterations =
                    self.preferred_internal_stabilization_iterations;
                scene.max_ccd_substeps = self.preferred_max_ccd_substeps;
                scene.normalized_prediction_distance = self.preferred_prediction_distance;
                scene.normalized_allowed_linear_error = self.preferred_allowed_linear_error;
                scene.fluid_particle_radius = self.preferred_fluid_particle_radius;
                scene.fluid_boundary_force_coefficient =
                    self.preferred_fluid_boundary_force_coefficient;
                scene.fluid_min_pressure_iterations = self.preferred_fluid_min_pressure_iterations;
                scene.fluid_max_pressure_iterations = self.preferred_fluid_max_pressure_iterations;
                scene.fluid_max_density_error = self.preferred_fluid_max_density_error;
                scene.fluid_min_divergence_iterations =
                    self.preferred_fluid_min_divergence_iterations;
                scene.fluid_max_divergence_iterations =
                    self.preferred_fluid_max_divergence_iterations;
                scene.fluid_max_divergence_error = self.preferred_fluid_max_divergence_error;
                self.set_scene(scene);
            }
            PendingAction::Open => self.open_dialog(),
            PendingAction::Replace(scene) => self.set_scene(*scene),
        }
    }

    fn open_dialog(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("Mechanica scene", &["json", "psandbox"])
            .pick_file()
        {
            match scene_io::load(&path) {
                Ok(scene) => {
                    self.set_scene(scene);
                    self.current_file = Some(path);
                    self.status = "Scene opened".into();
                    scene_io::clear_recovery();
                }
                Err(error) => self.status = error,
            }
        }
    }

    fn save(&mut self, ask_for_path: bool) -> bool {
        let path = if ask_for_path || self.current_file.is_none() {
            rfd::FileDialog::new()
                .add_filter("Mechanica scene", &["json", "psandbox"])
                .set_file_name("scene.json")
                .save_file()
        } else {
            self.current_file.clone()
        };
        let Some(path) = path else {
            return false;
        };
        let mut scene = self.scene.clone();
        scene.camera = Some(self.camera.into());
        match scene_io::save(&scene, &path) {
            Ok(()) => {
                self.current_file = Some(path);
                self.dirty = false;
                self.status = "Scene saved".into();
                scene_io::clear_recovery();
                true
            }
            Err(error) => {
                self.status = error;
                false
            }
        }
    }

    fn play_pause(&mut self) {
        if self.running {
            self.running = false;
            self.drag = None;
            self.selection_drag = None;
            self.resize_drag = None;
            self.physics.sync_scene(&mut self.scene, 1.0);
        } else {
            self.history.record(&self.scene);
            if self.experiment.is_none() {
                self.experiment = Some(self.scene.clone());
                self.physics.rebuild(&self.scene);
                self.clock.reset();
                self.tool_state.clear();
                self.drag = None;
                self.selection_drag = None;
                self.resize_drag = None;
            }
            self.running = true;
        }
    }

    fn reset(&mut self) {
        if let Some(scene) = self.experiment.clone()
            && self.scene != scene
        {
            self.history.record(&self.scene);
            self.scene = scene;
            self.physics.rebuild(&self.scene);
        }
        self.running = false;
        self.drag = None;
        self.selection_drag = None;
        self.resize_drag = None;
        self.selected.clear();
        self.tool_state.clear();
        self.inspector_drag_edit = false;
        self.clock.reset();
        for session in self.plots.values_mut() {
            session.clear(0.0);
        }
        plotting::record_plots(&mut self.plots, &self.physics, 0.0);
        traces::reset_traces(&mut self.traces, &self.scene, &self.physics, 0.0);
        self.status = "Returned to the original experiment setup".into();
    }

    fn single_step(&mut self) {
        self.history.record(&self.scene);
        if self.experiment.is_none() {
            self.experiment = Some(self.scene.clone());
            self.physics.rebuild(&self.scene);
            self.clock.reset();
        }
        self.running = false;
        self.drag = None;
        self.selection_drag = None;
        self.resize_drag = None;
        let removed = self.physics.step(&mut self.scene, None);
        let time = self.clock.simulation_time + f64::from(crate::physics::FIXED_DT);
        plotting::record_plots(&mut self.plots, &self.physics, time);
        traces::record_traces(&mut self.traces, &self.scene, &self.physics, time);
        self.physics.sync_scene(&mut self.scene, 1.0);
        self.clock.stepped();
        self.finish_culling(removed);
    }

    fn finish_culling(&mut self, removed: usize) {
        if removed > 0 {
            self.status = format!("Removed {removed} object(s) beyond the kill radius");
        }
        self.selected.retain(|id| {
            self.scene.body(*id).is_some() || self.scene.fluids.iter().any(|fluid| fluid.id == *id)
        });
        if self
            .drag
            .as_ref()
            .is_some_and(|drag| self.scene.body(drag.body).is_none())
        {
            self.drag = None;
            self.selection_drag = None;
            self.resize_drag = None;
        }
        self.plots.retain(|id, _| self.scene.body(*id).is_some());
        self.traces
            .retain(|id, _| self.scene.tracers.iter().any(|tracer| tracer.id == *id));
    }

    fn record_edit(&mut self) {
        self.history.record(&self.scene);
        self.dirty = true;
    }

    fn rebuild_after_edit(&mut self) {
        if self.running {
            self.physics.sync_scene(&mut self.scene, 1.0);
        }
        self.physics.rebuild(&self.scene);
    }

    fn save_recovery_snapshot(&mut self) {
        let mut scene = self.scene.clone();
        scene.camera = Some(self.camera.into());
        if let Err(error) = scene_io::save_recovery(&scene) {
            self.status = error;
        }
    }

    fn restore_history_scene(&mut self, scene: Scene) {
        self.scene = scene;
        self.selected.retain(|id| {
            self.scene.body(*id).is_some() || self.scene.fluids.iter().any(|fluid| fluid.id == *id)
        });
        self.drag = None;
        self.selection_drag = None;
        self.resize_drag = None;
        self.tool_state.clear();
        self.inspector_drag_edit = false;
        self.rebuild_after_edit();
        traces::reset_traces(
            &mut self.traces,
            &self.scene,
            &self.physics,
            self.clock.simulation_time,
        );
        self.dirty = true;
    }

    fn undo(&mut self) {
        if self.running {
            self.status = "Pause the experiment before using undo or redo".into();
            return;
        }
        if let Some(scene) = self.history.undo(&self.scene) {
            self.restore_history_scene(scene);
        }
    }

    fn redo(&mut self) {
        if self.running {
            self.status = "Pause the experiment before using undo or redo".into();
            return;
        }
        if let Some(scene) = self.history.redo(&self.scene) {
            self.restore_history_scene(scene);
        }
    }

    fn remove_bodies(&mut self, removed: &std::collections::HashSet<ObjectId>) {
        self.plots.retain(|id, _| !removed.contains(id));
        self.scene.bodies.retain(|body| !removed.contains(&body.id));
        self.scene
            .fluids
            .retain(|fluid| !removed.contains(&fluid.id));
        self.scene.joints.retain(|joint| {
            !joint.body_a.is_some_and(|id| removed.contains(&id))
                && !joint.body_b.is_some_and(|id| removed.contains(&id))
        });
        self.scene
            .tracers
            .retain(|tracer| !removed.contains(&tracer.body));
        self.traces.retain(|trace_id, _| {
            self.scene
                .tracers
                .iter()
                .any(|tracer| tracer.id == *trace_id)
        });
        if self
            .drag
            .as_ref()
            .is_some_and(|drag| removed.contains(&drag.body))
        {
            self.drag = None;
        }
        if self
            .tool_state
            .joint_first
            .is_some_and(|endpoint| endpoint.body.is_some_and(|id| removed.contains(&id)))
        {
            self.tool_state.joint_first = None;
        }
        self.selection_drag = None;
        self.resize_drag = None;
    }

    fn delete_selected(&mut self) {
        if self.selected.is_empty() {
            return;
        }
        let removed: std::collections::HashSet<_> = self.selected.iter().copied().collect();
        self.record_edit();
        self.remove_bodies(&removed);
        self.selected.clear();
        self.rebuild_after_edit();
    }

    fn carve_selected(&mut self) {
        let Some(cutter_id) = self
            .selected
            .first()
            .copied()
            .filter(|id| self.selected.len() == 1 && self.scene.body(*id).is_some())
        else {
            return;
        };
        if self.running {
            self.physics.sync_scene(&mut self.scene, 1.0);
        }
        let cutter = self.scene.body(cutter_id).unwrap().clone();
        let replacements: Vec<_> = self
            .scene
            .bodies
            .iter()
            .filter(|body| body.id != cutter_id)
            .filter_map(|body| {
                let shape = crate::model::carve_shape(body, &cutter);
                (shape.as_ref() != Some(&body.shape)).then_some((body.id, shape))
            })
            .collect();
        if replacements.is_empty() {
            self.status = "Place the cutter over another body to carve it".into();
            return;
        }

        let affected: Vec<_> = replacements.iter().map(|(id, _)| *id).collect();
        let carved_count = affected.len();
        let mut removed = std::collections::HashSet::new();
        self.record_edit();
        for (id, shape) in replacements {
            if let Some(shape) = shape {
                self.scene.body_mut(id).unwrap().shape = shape;
            } else {
                removed.insert(id);
            }
        }
        self.remove_bodies(&removed);
        self.selected = affected
            .iter()
            .copied()
            .filter(|id| self.scene.body(*id).is_some())
            .collect();
        for id in affected {
            self.traces.retain(|trace_id, _| {
                self.scene
                    .tracers
                    .iter()
                    .any(|tracer| tracer.id == *trace_id && tracer.body != id)
            });
        }
        self.rebuild_after_edit();
        traces::record_traces(
            &mut self.traces,
            &self.scene,
            &self.physics,
            self.clock.simulation_time,
        );
        self.status = if carved_count == 1 {
            "Carved 1 body; cutter preserved".into()
        } else {
            format!("Carved {carved_count} bodies; cutter preserved")
        };
    }

    fn duplicate_selected(&mut self) {
        let body_ids: Vec<_> = self
            .selected
            .iter()
            .copied()
            .filter(|id| self.scene.body(*id).is_some())
            .collect();
        if body_ids.is_empty() {
            return;
        }
        if self.running {
            self.physics.sync_scene(&mut self.scene, 1.0);
        }
        let offset = self
            .scene
            .selection_bounds(&body_ids)
            .map_or(0.5, |(min, max)| max.x - min.x + 0.5);
        self.record_edit();
        self.selected = self
            .scene
            .duplicate_bodies(&body_ids, Vec2::new(offset, 0.0));
        self.selection_drag = None;
        self.resize_drag = None;
        self.rebuild_after_edit();
        traces::record_traces(
            &mut self.traces,
            &self.scene,
            &self.physics,
            self.clock.simulation_time,
        );
    }

    fn freeze_selected(&mut self) {
        let body_ids: Vec<_> = self
            .selected
            .iter()
            .copied()
            .filter(|id| self.scene.body(*id).is_some())
            .collect();
        if body_ids.is_empty() {
            return;
        }
        self.record_edit();
        self.scene.freeze_bodies(&body_ids);
        for id in body_ids {
            self.physics.freeze_body(id);
        }
        self.rebuild_after_edit();
    }

    fn move_selected_z(&mut self, forward: bool) {
        let Some(id) = self
            .selected
            .first()
            .copied()
            .filter(|id| self.selected.len() == 1 && self.scene.body(*id).is_some())
        else {
            return;
        };
        let previous = self.scene.clone();
        let moved = if forward {
            self.scene.move_body_forward(id)
        } else {
            self.scene.move_body_backward(id)
        };
        if moved {
            self.history.record(&previous);
            self.dirty = true;
            self.status = if forward {
                "Moved body forward".into()
            } else {
                "Moved body backward".into()
            };
        }
    }

    fn finish_selection_drag(&mut self) {
        let Some(selection) = self.selection_drag.take() else {
            return;
        };
        if selection.dragged {
            self.selected = self
                .scene
                .bodies
                .iter()
                .filter(|body| {
                    crate::tools::drag_rect_contains(
                        selection.start,
                        selection.current,
                        body.position,
                    )
                })
                .map(|body| body.id)
                .collect();
        } else {
            self.selected.clear();
        }
    }

    fn snap(&self, point: Vec2) -> Vec2 {
        if self.snap {
            crate::tools::snap_to_grid(point, renderer::grid_spacing(self.camera.pixels_per_meter))
        } else {
            point
        }
    }

    fn fresh_color(&self) -> [u8; 4] {
        const PALETTE: [[u8; 3]; 12] = [
            [235, 110, 90],
            [244, 158, 66],
            [236, 196, 64],
            [140, 190, 80],
            [65, 170, 125],
            [50, 175, 180],
            [70, 125, 205],
            [135, 105, 200],
            [178, 105, 190],
            [225, 110, 155],
            [210, 80, 85],
            [165, 125, 90],
        ];
        let candidates: Vec<_> = PALETTE
            .iter()
            .filter(|color| {
                !self.scene.bodies.iter().any(|body| {
                    body.color[0] == color[0]
                        && body.color[1] == color[1]
                        && body.color[2] == color[2]
                }) && !self.scene.joints.iter().any(|joint| {
                    joint.color[0] == color[0]
                        && joint.color[1] == color[1]
                        && joint.color[2] == color[2]
                }) && !self.scene.tracers.iter().any(|tracer| {
                    tracer.color[0] == color[0]
                        && tracer.color[1] == color[1]
                        && tracer.color[2] == color[2]
                })
            })
            .collect();
        let color = if candidates.is_empty() {
            &PALETTE[fastrand::usize(..PALETTE.len())]
        } else {
            candidates[fastrand::usize(..candidates.len())]
        };
        [color[0], color[1], color[2], 255]
    }

    fn finish_polygon(&mut self) {
        if self.tool_state.polygon.len() < 3 {
            self.status = "Add at least three vertices before finishing the polygon".into();
            return;
        }
        let mut points = self.tool_state.polygon.clone();
        let Some(center) = polygon_centroid(&points) else {
            self.status = "Polygon area is too small".into();
            return;
        };
        let mut vertices: Vec<_> = points.drain(..).map(|point| point - center).collect();
        if signed_area(&vertices) < 0.0 {
            vertices.reverse();
        }
        let shape = Shape::Polygon { vertices };
        if let Err(error) = shape.validate() {
            self.status = error;
            return;
        }
        self.record_edit();
        let id = self.scene.next_id();
        let mut body = Body::new(id, shape, center);
        body.color = self.fresh_color();
        self.scene.bodies.push(body);
        self.selected = vec![id];
        self.tool_state.clear();
        self.tool = Tool::Select;
        self.rebuild_after_edit();
        self.status = "Polygon created".into();
    }

    fn finish_drag_shape(&mut self, start: Vec2, end: Vec2, square: bool) {
        let id = self.scene.next_id();
        let (shape, position) = match self.tool {
            Tool::Box => {
                let mut delta = end - start;
                if square {
                    let size = delta.x.abs().max(delta.y.abs());
                    delta.x = size * if delta.x < 0.0 { -1.0 } else { 1.0 };
                    delta.y = size * if delta.y < 0.0 { -1.0 } else { 1.0 };
                }
                let half = Vec2::new(delta.x.abs().max(0.01) / 2.0, delta.y.abs().max(0.01) / 2.0);
                (Shape::Box { half_extents: half }, start + delta * 0.5)
            }
            Tool::Circle => (
                Shape::Circle {
                    radius: start.distance(end).max(0.005),
                },
                start,
            ),
            _ => return,
        };
        self.record_edit();
        let mut body = Body::new(id, shape, position);
        body.color = self.fresh_color();
        self.scene.bodies.push(body);
        self.selected = vec![id];
        self.rebuild_after_edit();
        self.tool_state.clear();
        self.tool = Tool::Select;
    }

    fn finish_fluid(&mut self, start: Vec2, end: Vec2) {
        let min = Vec2::new(start.x.min(end.x), start.y.min(end.y));
        let max = Vec2::new(start.x.max(end.x), start.y.max(end.y));
        let region = match FluidRegion::from_rect_with_radius(
            self.scene.next_id(),
            min,
            max,
            self.scene.fluid_particle_radius,
        ) {
            Ok(region) => region,
            Err(error) => {
                self.status = error;
                return;
            }
        };
        let particle_total = self
            .scene
            .fluids
            .iter()
            .map(|fluid| fluid.particles.len())
            .sum::<usize>()
            .saturating_add(region.particles.len());
        if particle_total > MAX_FLUID_PARTICLES {
            self.status = format!("Scene cannot exceed {MAX_FLUID_PARTICLES} liquid particles");
            return;
        }
        let particles = region.particles.len();
        let id = region.id;
        self.record_edit();
        self.scene.fluids.push(region);
        self.selected = vec![id];
        self.rebuild_after_edit();
        self.tool_state.clear();
        self.tool = Tool::Select;
        self.status = format!("Created liquid with {particles} particles");
    }

    fn finish_joint(&mut self, second: Endpoint) {
        let Some(first) = self.tool_state.joint_first.take() else {
            return;
        };
        if first.body.is_none() && second.body.is_none() {
            self.status = "Attach the constraint to at least one body".into();
            return;
        }
        if first.body == second.body && first.body.is_some() {
            self.status = "Choose two different bodies, or one body and empty space".into();
            return;
        }
        let local = |endpoint: Endpoint| {
            endpoint
                .body
                .and_then(|id| self.scene.body(id))
                .map_or(endpoint.world, |body| body.local_point(endpoint.world))
        };
        let anchor_a = local(first);
        let anchor_b = local(second);
        let kind = match self.tool {
            Tool::Axle => JointKind::Revolute {
                motor_enabled: false,
                motor_speed: 2.0,
                motor_torque: 1000.0,
            },
            Tool::Spring => JointKind::Spring {
                rest_length: first.world.distance(second.world),
                stiffness: 2000.0,
                damping: 100.0,
            },
            Tool::Glue => JointKind::Fixed,
            _ => return,
        };
        self.record_edit();
        self.scene.joints.push(Joint {
            id: self.scene.next_id(),
            body_a: first.body,
            body_b: second.body,
            anchor_a,
            anchor_b,
            kind,
            color: self.fresh_color(),
            glue_marker_size: (self.tool == Tool::Glue)
                .then_some(20.0 / self.camera.pixels_per_meter),
            axle_marker_size: (self.tool == Tool::Axle)
                .then_some(20.0 / self.camera.pixels_per_meter),
        });
        self.selected = first.body.or(second.body).into_iter().collect();
        self.tool_state.clear();
        self.tool = Tool::Select;
        self.rebuild_after_edit();
        self.status = "Constraint created; select an attached body to tune or remove it".into();
    }

    fn create_joint_at(&mut self, world: Vec2) {
        let Some(body) = self.scene.hit_test(world) else {
            self.status = "Click a body to create an axle or glue joint".into();
            return;
        };
        let underneath = self.scene.hit_test_excluding(world, body);
        self.tool_state.joint_first = Some(Endpoint {
            body: Some(body),
            world,
        });
        self.finish_joint(Endpoint {
            body: underneath,
            world,
        });
    }

    fn create_tracer_at(&mut self, world: Vec2) {
        let Some(body) = self.scene.hit_test(world) else {
            self.status = "Click a point on a body to attach a tracer".into();
            return;
        };
        let local_anchor = self.scene.body(body).unwrap().local_point(self.snap(world));
        self.record_edit();
        self.scene.tracers.push(Tracer {
            id: self.scene.next_id(),
            body,
            local_anchor,
            color: self.fresh_color(),
            stroke_width: DEFAULT_TRACER_STROKE_WIDTH,
            duration: DEFAULT_TRACER_DURATION,
        });
        self.selected = vec![body];
        self.rebuild_after_edit();
        traces::record_traces(
            &mut self.traces,
            &self.scene,
            &self.physics,
            self.clock.simulation_time,
        );
        self.status = "Tracer attached; edit its color, width, or duration in the inspector".into();
        self.tool = Tool::Select;
    }

    fn handle_keyboard(&mut self, context: &egui::Context) {
        let input = context.input(|input| {
            (
                input.key_pressed(Key::Space),
                input.key_pressed(Key::Escape),
                input.key_pressed(Key::Enter),
                input.key_pressed(Key::Delete),
                input.key_pressed(Key::V),
                input.key_pressed(Key::B),
                input.key_pressed(Key::D),
                input.key_pressed(Key::P),
                input.key_pressed(Key::G),
                input.key_pressed(Key::A),
                input.key_pressed(Key::S),
                input.modifiers.command,
                input.key_pressed(Key::Z),
                input.key_pressed(Key::Y),
                input.key_pressed(Key::D),
                input.key_pressed(Key::O),
                input.key_pressed(Key::N),
                input.key_pressed(Key::T),
                input.key_pressed(Key::R),
                input.key_pressed(Key::L),
            )
        });
        if context.egui_wants_keyboard_input() {
            return;
        }
        if input.0 {
            self.play_pause();
        }
        if input.1 {
            self.tool_state.clear();
            self.drag = None;
            self.selection_drag = None;
            self.resize_drag = None;
            self.selected.clear();
        }
        if input.2 && self.tool == Tool::Polygon {
            self.finish_polygon();
        }
        if input.3 {
            self.delete_selected();
        }
        let tool = if input.4 {
            Some(Tool::Select)
        } else if input.5 {
            Some(Tool::Box)
        } else if input.6 {
            Some(Tool::Circle)
        } else if input.7 {
            Some(Tool::Polygon)
        } else if input.8 {
            Some(Tool::Glue)
        } else if input.9 {
            Some(Tool::Axle)
        } else if input.10 && !input.11 {
            Some(Tool::Spring)
        } else if input.17 {
            Some(Tool::Tracer)
        } else if input.18 {
            Some(Tool::Resize)
        } else if input.19 {
            Some(Tool::Fluid)
        } else {
            None
        };
        if let Some(tool) = tool {
            self.tool = tool;
            self.tool_state.clear();
            self.selection_drag = None;
            self.resize_drag = None;
        }
        if input.11 && input.12 {
            if context.input(|input| input.modifiers.shift) {
                self.redo();
            } else {
                self.undo();
            }
        }
        if input.11 && input.13 {
            self.redo();
        }
        if input.11 && input.14 {
            self.duplicate_selected();
        }
        if input.11 && input.10 {
            self.save(false);
        }
        if input.11 && input.15 {
            self.request_action(PendingAction::Open);
        }
        if input.11 && input.16 {
            self.request_action(PendingAction::New);
        }
    }

    fn show_menu_and_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.menu_button("☰", |ui| {
                ui.heading("File");
                ui.indent("file_actions", |ui| {
                    if ui.button("New    Ctrl+N").clicked() {
                        self.request_action(PendingAction::New);
                        ui.close();
                    }
                    if ui.button("Open…    Ctrl+O").clicked() {
                        self.request_action(PendingAction::Open);
                        ui.close();
                    }
                    if ui.button("Save    Ctrl+S").clicked() {
                        self.save(false);
                        ui.close();
                    }
                    if ui.button("Save As…").clicked() {
                        self.save(true);
                        ui.close();
                    }
                });
                ui.separator();
                ui.heading("Examples");
                ui.indent("example_actions", |ui| {
                    for (name, scene) in [
                        ("Playground", examples::starter()),
                        ("Box stack", examples::stack()),
                        ("Pendulum", examples::pendulum()),
                        ("Motorized wheel", examples::motorized_wheel()),
                        ("Spring", examples::spring()),
                        ("Liquid tank", examples::fluid_tank()),
                        ("Stress test — 500 bodies", examples::stress()),
                    ] {
                        if ui.button(name).clicked() {
                            self.request_action(PendingAction::Replace(Box::new(scene)));
                            ui.close();
                        }
                    }
                });
                ui.separator();
                ui.heading("Simulation");
                ui.indent("simulation_actions", |ui| {
                    if ui.button("Step").clicked() {
                        self.single_step();
                        ui.close();
                    }
                    if ui
                        .button("Reset")
                        .on_hover_text("Return to the original pre-simulation setup")
                        .clicked()
                    {
                        self.reset();
                        ui.close();
                    }
                });
                ui.separator();
                if ui.button("Settings").clicked() {
                    self.show_settings = true;
                    ui.close();
                }
                if ui.button("Help / shortcuts").clicked() {
                    self.show_help = true;
                    ui.close();
                }
            })
            .response
            .on_hover_text("Menu");
            ui.separator();
            let snap_changed = ui.checkbox(&mut self.snap, "Snap").changed();
            let grid_changed = ui.checkbox(&mut self.show_grid, "Grid").changed();
            if snap_changed || grid_changed {
                self.save_preferences();
            }
            if ui.button("Reset camera").clicked() {
                self.camera = Camera::default();
            }
            ui.separator();
            for tool in Tool::ALL {
                let [red, green, blue] = tool.icon_color();
                let font_id = egui::TextStyle::Body.resolve(ui.style());
                let selected = self.tool == tool;
                let mut text = egui::text::LayoutJob::default();
                text.append(
                    tool.icon(),
                    0.0,
                    egui::TextFormat {
                        font_id: font_id.clone(),
                        color: Color32::from_rgb(red, green, blue),
                        ..Default::default()
                    },
                );
                text.append(
                    &format!(" {}", tool.label()),
                    0.0,
                    egui::TextFormat {
                        font_id,
                        color: Color32::PLACEHOLDER,
                        ..Default::default()
                    },
                );
                if ui
                    .selectable_label(selected, text)
                    .on_hover_text(format!("{}\nShortcut: {}", tool.hint(), tool.shortcut()))
                    .clicked()
                {
                    self.tool = tool;
                    self.tool_state.clear();
                    self.drag = None;
                    self.selection_drag = None;
                    self.resize_drag = None;
                }
            }
        });
    }

    fn open_plot(&mut self, id: ObjectId) {
        if self.scene.body(id).is_none() {
            return;
        }
        self.plots
            .entry(id)
            .or_insert_with(|| PlotSession::new(self.clock.simulation_time));
        plotting::record_plots(&mut self.plots, &self.physics, self.clock.simulation_time);
    }

    fn show_inspector(&mut self, ui: &mut Ui) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            let value_drag_in_progress = ui.input(|input| {
                input.pointer.button_down(PointerButton::Primary)
                    || input.pointer.button_down(PointerButton::Middle)
            });
            let coalesce_edit = self.inspector_drag_edit;
            let previous = self.scene.clone();
            let locked = self.running;
            let result = inspector::show(ui, &mut self.scene, &self.selected, locked);
            if let Some(id) = result.plot_body {
                self.open_plot(id);
            }
            if let Some(id) = result.clear_trace {
                if let Some(session) = self.traces.get_mut(&id) {
                    session.points.clear();
                }
                traces::record_traces(
                    &mut self.traces,
                    &self.scene,
                    &self.physics,
                    self.clock.simulation_time,
                );
                self.status = "Trace cleared".into();
            }
            let edit_occurred = previous != self.scene
                || result.resize_body.is_some()
                || result.delete_joint.is_some()
                || result.delete_tracer.is_some()
                || result.delete_fluid.is_some()
                || result.freeze_linear_velocity.is_some()
                || result.freeze_angular_velocity.is_some();
            if edit_occurred {
                let particle_radius_changed =
                    previous.fluid_particle_radius != self.scene.fluid_particle_radius;
                let resized_body = result.resize_body.map(|(id, _, _)| id);
                let reset_body =
                    (self.selected.len() == 1)
                        .then(|| self.selected[0])
                        .filter(|id| {
                            let before = previous.body(*id);
                            let after = self.scene.body(*id);
                            before.is_some_and(|before| {
                                after.is_some_and(|after| {
                                    before.position != after.position
                                        || before.rotation != after.rotation
                                })
                            })
                        });
                if !coalesce_edit {
                    self.history.record(&previous);
                }
                self.dirty = true;
                if let Some(id) = result.delete_joint {
                    self.scene.joints.retain(|joint| joint.id != id);
                }
                if let Some(id) = result.delete_tracer {
                    self.scene.tracers.retain(|tracer| tracer.id != id);
                }
                if let Some(id) = result.delete_fluid {
                    self.scene.fluids.retain(|fluid| fluid.id != id);
                    self.selected.retain(|selected| *selected != id);
                }
                if let Some(id) = result.freeze_linear_velocity {
                    if let Some(body) = self.scene.body_mut(id) {
                        body.linear_velocity = Vec2::ZERO;
                    }
                    self.physics.freeze_linear_body(id);
                }
                if let Some(id) = result.freeze_angular_velocity {
                    if let Some(body) = self.scene.body_mut(id) {
                        body.angular_velocity = 0.0;
                    }
                    self.physics.freeze_angular_body(id);
                }
                if let Some((id, scale, fixed)) = result.resize_body
                    && let Err(error) = self.scene.resize_body(id, scale, fixed)
                {
                    self.status = error;
                }
                let reset_body = reset_body.or(resized_body);
                if particle_radius_changed {
                    self.preferred_fluid_particle_radius = self.scene.fluid_particle_radius;
                    self.save_preferences();
                }
                self.rebuild_after_edit();
                if let Some(body) = reset_body {
                    self.traces.retain(|id, _| {
                        self.scene
                            .tracers
                            .iter()
                            .any(|tracer| tracer.id == *id && tracer.body != body)
                    });
                }
                traces::prune_traces(&mut self.traces, &self.scene, self.clock.simulation_time);
                if reset_body.is_some() {
                    traces::record_traces(
                        &mut self.traces,
                        &self.scene,
                        &self.physics,
                        self.clock.simulation_time,
                    );
                }
            }
            self.inspector_drag_edit =
                value_drag_in_progress && (self.inspector_drag_edit || edit_occurred);
        });
    }

    fn show_simulation_controls(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let (icon, label) = if self.running {
                ("⏸", "Pause")
            } else {
                ("▶", "Play")
            };
            if ui
                .button(RichText::new(icon).strong())
                .on_hover_text(format!("{label} (Space)"))
                .clicked()
            {
                self.play_pause();
            }
            if ui
                .add_enabled(self.history.can_undo(), egui::Button::new("↶"))
                .on_hover_text("Undo (Ctrl+Z)")
                .clicked()
            {
                self.undo();
            }
            if ui
                .add_enabled(self.history.can_redo(), egui::Button::new("↷"))
                .on_hover_text("Redo (Ctrl+Shift+Z)")
                .clicked()
            {
                self.redo();
            }
            ui.separator();
            ui.label("Speed");
            ComboBox::from_id_salt("speed")
                .selected_text(format!("{}×", self.speed))
                .show_ui(ui, |ui| {
                    for speed in [0.25, 0.5, 1.0, 2.0, 4.0] {
                        ui.selectable_value(&mut self.speed, speed, format!("{speed}×"));
                    }
                });
            ui.separator();
            ui.label(format!("{:.2} s", self.clock.simulation_time));
            ui.label(format!("{} bodies", self.scene.bodies.len()));
            ui.label(format!("{:.0} FPS", self.fps));
            if self.dirty {
                ui.label(RichText::new("Unsaved").color(Color32::from_rgb(240, 190, 80)));
            } else {
                ui.label("Saved");
            }
            ui.separator();
            ui.add(egui::Label::new(&self.status).truncate());
        });
    }

    fn hit_test_selectable(&self, viewport: Rect, world: Vec2) -> Option<ObjectId> {
        self.scene.hit_test(world).or_else(|| {
            renderer::liquid_at_point(
                viewport,
                self.camera,
                &self.scene.fluids,
                self.scene.fluid_particle_radius,
                world,
            )
        })
    }

    fn show_selection_menu(
        &mut self,
        response: &egui::Response,
        open: Option<egui::SetOpenCommand>,
    ) {
        let body_count = self
            .selected
            .iter()
            .filter(|id| self.scene.body(**id).is_some())
            .count();
        let has_body = body_count > 0;
        let selected_body = (self.selected.len() == 1)
            .then(|| self.selected[0])
            .filter(|id| self.scene.body(*id).is_some());
        let can_move_forward = selected_body.is_some_and(|id| self.scene.can_move_body_forward(id));
        let can_move_backward =
            selected_body.is_some_and(|id| self.scene.can_move_body_backward(id));
        egui::Popup::context_menu(response)
            .open_memory(open)
            .show(|ui| {
                if self.selected.len() > 1 {
                    let noun = if body_count == self.selected.len() {
                        "bodies"
                    } else {
                        "objects"
                    };
                    ui.label(format!("{} {noun} selected", self.selected.len()));
                }
                if ui
                    .add_enabled(can_move_forward, egui::Button::new("Move forward"))
                    .on_hover_text("Move this body past the next overlapping body toward the front")
                    .clicked()
                {
                    self.move_selected_z(true);
                    ui.close();
                }
                if ui
                    .add_enabled(can_move_backward, egui::Button::new("Move backward"))
                    .on_hover_text("Move this body past the next overlapping body toward the back")
                    .clicked()
                {
                    self.move_selected_z(false);
                    ui.close();
                }
                if body_count == 1
                    && self.selected.len() == 1
                    && ui
                        .button("Carve out")
                        .on_hover_text(
                            "Subtract this body from every overlapping body and preserve the cutter",
                        )
                        .clicked()
                {
                    self.carve_selected();
                    ui.close();
                }
                if has_body && ui.button("Duplicate").clicked() {
                    self.duplicate_selected();
                    ui.close();
                }
                if ui.button("Delete").clicked() {
                    self.delete_selected();
                    ui.close();
                }
                if has_body && ui.button("Freeze").clicked() {
                    self.freeze_selected();
                    ui.close();
                }
            });
    }

    fn resize_interaction_at(
        &self,
        viewport: Rect,
        pointer: Pos2,
    ) -> Option<(ObjectId, ResizeInteraction)> {
        let id = (self.selected.len() == 1).then(|| self.selected[0])?;
        let body = self.scene.body(id)?;
        let (min, max) = body.shape.local_bounds();
        let mut nearest = 10.0;
        let mut interaction = None;
        for handle in ResizeHandle::ALL {
            let point = self
                .camera
                .world_to_screen(viewport, body.world_point(handle.local_position(min, max)));
            let distance = point.distance(pointer);
            if distance < nearest {
                nearest = distance;
                interaction = Some(ResizeInteraction::Scale(handle));
            }
        }
        let rotation_point = renderer::resize_rotation_screen_position(viewport, self.camera, body);
        if rotation_point.distance(pointer) < nearest {
            interaction = Some(ResizeInteraction::Rotate);
        }
        interaction.map(|interaction| (id, interaction))
    }

    fn update_resize(&mut self, world: Vec2) {
        let Some((id, interaction, last_world, recorded)) = self
            .resize_drag
            .as_ref()
            .map(|drag| (drag.body, drag.interaction, drag.last_world, drag.recorded))
        else {
            return;
        };
        if self.running {
            self.physics.sync_scene(&mut self.scene, 1.0);
        }
        match interaction {
            ResizeInteraction::Scale(handle) => {
                let Some(body) = self.scene.body(id) else {
                    self.resize_drag = None;
                    return;
                };
                let delta = (world - last_world).rotate(-body.rotation);
                let (min, max) = body.shape.local_bounds();
                let mut scale = handle.scale(min, max, delta);
                if matches!(body.shape, Shape::Circle { .. }) {
                    let factor = if scale.x == 1.0 { scale.y } else { scale.x };
                    scale = Vec2::new(factor, factor);
                }
                let scale = match &body.shape {
                    Shape::Circle { radius } => {
                        let factor = if scale.x == 1.0 { scale.y } else { scale.x };
                        let minimum = 0.005 / radius;
                        Vec2::new(factor.max(minimum), factor.max(minimum))
                    }
                    Shape::Box { half_extents } => Vec2::new(
                        scale.x.max(0.005 / half_extents.x),
                        scale.y.max(0.005 / half_extents.y),
                    ),
                    Shape::Polygon { .. } | Shape::MultiPolygon { .. } => {
                        Vec2::new(scale.x.max(0.000001), scale.y.max(0.000001))
                    }
                };
                if (scale.x - 1.0).abs() < f32::EPSILON && (scale.y - 1.0).abs() < f32::EPSILON {
                    return;
                }
                let fixed = handle.opposite().local_position(min, max);
                let previous = self.scene.clone();
                if let Err(error) = self.scene.resize_body(id, scale, fixed) {
                    self.status = error;
                    return;
                }
                if !recorded {
                    self.history.record(&previous);
                    self.dirty = true;
                }
                self.physics.rebuild(&self.scene);
                if !recorded {
                    self.traces.retain(|trace_id, _| {
                        self.scene
                            .tracers
                            .iter()
                            .any(|tracer| tracer.id == *trace_id && tracer.body != id)
                    });
                }
            }
            ResizeInteraction::Rotate => {
                let Some(body) = self.scene.body(id) else {
                    self.resize_drag = None;
                    return;
                };
                let previous = (last_world - body.position)
                    .y
                    .atan2((last_world - body.position).x);
                let current = (world - body.position).y.atan2((world - body.position).x);
                let delta = (current - previous + std::f32::consts::PI)
                    .rem_euclid(std::f32::consts::TAU)
                    - std::f32::consts::PI;
                if delta.abs() < f32::EPSILON {
                    return;
                }
                if !recorded {
                    self.record_edit();
                }
                self.scene.body_mut(id).unwrap().rotation += delta;
                self.physics.rebuild(&self.scene);
                if !recorded {
                    self.traces.retain(|trace_id, _| {
                        self.scene
                            .tracers
                            .iter()
                            .any(|tracer| tracer.id == *trace_id && tracer.body != id)
                    });
                }
            }
        }
        traces::record_traces(
            &mut self.traces,
            &self.scene,
            &self.physics,
            self.clock.simulation_time,
        );
        if let Some(drag) = self.resize_drag.as_mut() {
            drag.last_world = world;
            drag.recorded = true;
        }
    }

    fn show_canvas(&mut self, ui: &mut Ui) {
        let viewport = ui.available_rect_before_wrap();
        self.camera.fit_default_view(viewport);
        let response = ui.allocate_rect(viewport, Sense::click_and_drag());
        let painter = ui.painter_at(viewport);
        renderer::draw_background(
            &painter,
            viewport,
            self.scene.sky_top,
            self.scene.sky_bottom,
        );
        if self.show_grid {
            renderer::draw_grid(&painter, viewport, self.camera);
        }
        let liquid_cache = (!self.running).then_some(&mut self.liquid_cache);
        renderer::draw_scene(
            &painter,
            viewport,
            self.camera,
            &self.scene,
            renderer::TrailView {
                traces: &self.traces,
                time: self.clock.simulation_time,
            },
            &self.selected,
            liquid_cache,
        );
        let selection_preview = self.selection_drag.as_ref().map(|selection| ToolState {
            start: Some(selection.start),
            current: Some(selection.current),
            ..ToolState::default()
        });
        let preview_state = if self.tool == Tool::Select {
            selection_preview.as_ref().unwrap_or(&self.tool_state)
        } else {
            &self.tool_state
        };
        renderer::draw_tool_preview(&painter, viewport, self.camera, self.tool, preview_state);
        if self.tool == Tool::Resize && self.selected.len() == 1 {
            let body = self.scene.body(self.selected[0]);
            if let Some(body) = body {
                let (active_handle, rotating, angle_delta) =
                    self.resize_drag
                        .as_ref()
                        .map_or((None, false, None), |drag| match drag.interaction {
                            ResizeInteraction::Scale(handle) => (Some(handle), false, None),
                            ResizeInteraction::Rotate => {
                                let delta = (body.rotation - drag.start_rotation
                                    + std::f32::consts::PI)
                                    .rem_euclid(std::f32::consts::TAU)
                                    - std::f32::consts::PI;
                                (None, true, Some(delta.to_degrees()))
                            }
                        });
                renderer::draw_resize_overlay(
                    &painter,
                    viewport,
                    self.camera,
                    body,
                    renderer::ResizeOverlay {
                        active_handle,
                        rotating,
                        angle_delta,
                        font_size: self.font_size,
                    },
                );
            }
        }
        renderer::draw_scale_indicator(
            &painter,
            viewport,
            self.camera,
            self.font_size * 0.75,
            self.scene.sky_bottom,
        );
        painter.text(
            Pos2::new(viewport.left() + 12.0, viewport.bottom() - 10.0),
            egui::Align2::LEFT_BOTTOM,
            "Pan: right drag  ·  Zoom: mouse wheel",
            egui::FontId::proportional(self.font_size * 0.75),
            Color32::from_rgb(135, 145, 156),
        );
        renderer::draw_rounded_canvas(
            &painter,
            viewport,
            12.0,
            Color32::from_rgb(35, 40, 47),
            egui::Stroke::new(1.0, Color32::from_rgb(75, 84, 94)),
        );
        self.handle_canvas(ui, viewport, &response);
    }

    fn handle_canvas(&mut self, ui: &mut Ui, viewport: Rect, response: &egui::Response) {
        let pointer = response
            .interact_pointer_pos()
            .or_else(|| ui.ctx().pointer_hover_pos());
        let menu_open = if response.container_secondary_clicked() {
            let clicked_body =
                pointer
                    .filter(|point| viewport.contains(*point))
                    .and_then(|point| {
                        self.hit_test_selectable(
                            viewport,
                            self.camera.screen_to_world(viewport, point),
                        )
                    });
            if let Some(id) = clicked_body
                && !self.selected.contains(&id)
            {
                self.selected = vec![id];
            }
            Some(egui::SetOpenCommand::Bool(clicked_body.is_some()))
        } else if response.container_clicked() {
            Some(egui::SetOpenCommand::Bool(false))
        } else {
            None
        };
        self.show_selection_menu(response, menu_open);
        if response.hovered() {
            let scroll = ui.ctx().input(|input| input.smooth_scroll_delta.y);
            if scroll.abs() > 0.0
                && let Some(pointer) = pointer.filter(|point| viewport.contains(*point))
            {
                self.camera.zoom_at(
                    viewport,
                    pointer,
                    (scroll * 0.0015).exp(),
                    self.scene.kill_radius,
                );
            }
        }
        let primary_released = response.drag_stopped_by(PointerButton::Primary)
            || ui
                .ctx()
                .input(|input| input.pointer.button_released(PointerButton::Primary));
        if primary_released && self.tool == Tool::Select && self.selection_drag.is_some() {
            self.finish_selection_drag();
        }
        if primary_released && self.tool == Tool::Resize {
            self.resize_drag = None;
        }
        let panning = response.dragged_by(PointerButton::Secondary);
        if panning {
            let delta = ui.ctx().input(|input| input.pointer.delta());
            self.camera.pan_pixels(delta);
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            return;
        }
        let Some(pointer) = pointer.filter(|point| viewport.contains(*point)) else {
            return;
        };
        let world = self.camera.screen_to_world(viewport, pointer);
        let snapped = self.snap(world);
        if matches!(
            self.tool,
            Tool::Polygon | Tool::Axle | Tool::Spring | Tool::Glue
        ) {
            self.tool_state.current = Some(snapped);
        }

        match self.tool {
            Tool::Box | Tool::Circle | Tool::Fluid => {
                if response.drag_started_by(PointerButton::Primary) {
                    self.tool_state.start = Some(snapped);
                    self.tool_state.current = Some(snapped);
                }
                if response.dragged_by(PointerButton::Primary) && self.tool_state.start.is_some() {
                    self.tool_state.current = Some(snapped);
                }
                if response.drag_stopped_by(PointerButton::Primary)
                    && let Some(start) = self.tool_state.start
                {
                    if self.tool == Tool::Fluid {
                        self.finish_fluid(start, snapped);
                    } else {
                        let square = ui.ctx().input(|input| input.modifiers.shift);
                        self.finish_drag_shape(start, snapped, square);
                    }
                }
            }
            Tool::Select => {
                if response.is_pointer_button_down_on()
                    && ui
                        .ctx()
                        .input(|input| input.pointer.button_pressed(PointerButton::Primary))
                {
                    let ctrl = ui.ctx().input(|input| input.modifiers.ctrl);
                    let clicked_body = self.hit_test_selectable(viewport, world);
                    if ctrl {
                        self.drag = None;
                        self.selection_drag = None;
                        self.resize_drag = None;
                        if let Some(id) = clicked_body {
                            if let Some(index) =
                                self.selected.iter().position(|selected| *selected == id)
                            {
                                self.selected.remove(index);
                            } else {
                                self.selected.push(id);
                            }
                        }
                    } else if let Some(id) = clicked_body {
                        self.selection_drag = None;
                        self.resize_drag = None;
                        self.drag = None;
                        if self.scene.body(id).is_none() {
                            self.selected = vec![id];
                        } else {
                            let running = self.running;
                            let group = if !running
                                && self.selected.len() > 1
                                && self.selected.contains(&id)
                            {
                                self.selected
                                    .iter()
                                    .copied()
                                    .filter(|id| self.scene.body(*id).is_some())
                                    .collect()
                            } else {
                                self.selected = vec![id];
                                vec![id]
                            };
                            let (position, local_anchor) = {
                                let body = self.scene.body(id).unwrap();
                                (body.position, body.local_point(world))
                            };
                            self.tool_state.current = Some(world);
                            self.drag = Some(DragState {
                                body: id,
                                offset: position - world,
                                local_anchor,
                                running,
                                group,
                                recorded: false,
                            });
                        }
                    } else {
                        self.drag = None;
                        self.selection_drag = Some(SelectionDrag {
                            start: world,
                            current: world,
                            dragged: false,
                        });
                    }
                }
                if response.dragged_by(PointerButton::Primary) {
                    if let Some(selection) = self.selection_drag.as_mut() {
                        selection.current = world;
                        selection.dragged = true;
                    }
                    let drag_data = self.drag.as_ref().map(|drag| {
                        (
                            drag.body,
                            drag.offset,
                            drag.running,
                            drag.group.clone(),
                            drag.recorded,
                        )
                    });
                    if let Some((id, offset, running, group, recorded)) = drag_data {
                        if running {
                            self.tool_state.current = Some(world);
                        } else {
                            let position = self.snap(world + offset);
                            let current =
                                self.scene.body(id).map_or(position, |body| body.position);
                            let delta = position - current;
                            if delta != Vec2::ZERO {
                                if !recorded {
                                    self.record_edit();
                                }
                                self.scene.translate_bodies(&group, delta);
                                self.drag.as_mut().unwrap().recorded = true;
                            }
                        }
                    }
                }
                if primary_released {
                    if let Some((id, offset, group)) = self
                        .drag
                        .as_ref()
                        .filter(|drag| !drag.running)
                        .map(|drag| (drag.body, drag.offset, drag.group.clone()))
                    {
                        let moved = self.scene.body(id).is_some_and(|body| {
                            self.tool_state
                                .current
                                .is_some_and(|start| body.position != start + offset)
                        });
                        self.rebuild_after_edit();
                        if moved {
                            self.traces.retain(|trace_id, _| {
                                self.scene.tracers.iter().any(|tracer| {
                                    tracer.id == *trace_id && !group.contains(&tracer.body)
                                })
                            });
                            traces::record_traces(
                                &mut self.traces,
                                &self.scene,
                                &self.physics,
                                self.clock.simulation_time,
                            );
                        }
                    }
                    self.drag = None;
                }
            }
            Tool::Resize => {
                if response.is_pointer_button_down_on()
                    && ui
                        .ctx()
                        .input(|input| input.pointer.button_pressed(PointerButton::Primary))
                {
                    if let Some((id, interaction)) = self.resize_interaction_at(viewport, pointer) {
                        self.selected = vec![id];
                        self.resize_drag = Some(ResizeDrag {
                            body: id,
                            interaction,
                            last_world: world,
                            start_rotation: self.scene.body(id).map_or(0.0, |body| body.rotation),
                            recorded: false,
                        });
                    } else {
                        let ctrl = ui.ctx().input(|input| input.modifiers.ctrl);
                        let clicked_body = self.hit_test_selectable(viewport, world);
                        if ctrl {
                            if let Some(id) = clicked_body {
                                if let Some(index) =
                                    self.selected.iter().position(|selected| *selected == id)
                                {
                                    self.selected.remove(index);
                                } else {
                                    self.selected.push(id);
                                }
                            } else {
                                self.tool = Tool::Select;
                            }
                        } else if let Some(id) = clicked_body {
                            self.selected = vec![id];
                        } else {
                            self.selected.clear();
                            self.tool = Tool::Select;
                        }
                        self.resize_drag = None;
                    }
                }
                if response.dragged_by(PointerButton::Primary) {
                    self.update_resize(world);
                }
            }
            Tool::Tracer => {
                if response.clicked() {
                    self.create_tracer_at(world);
                }
            }
            Tool::Polygon => {
                if response.double_clicked() {
                    self.finish_polygon();
                } else if response.clicked() {
                    self.tool_state.polygon.push(snapped);
                }
            }
            Tool::Axle | Tool::Glue => {
                if response.clicked() {
                    self.create_joint_at(world);
                }
            }
            Tool::Spring => {
                if response.clicked() {
                    let endpoint = Endpoint {
                        body: self.scene.hit_test(world),
                        world,
                    };
                    if self.tool_state.joint_first.is_none() {
                        self.tool_state.joint_first = Some(endpoint);
                        self.status = "Now click the second body or an empty-space anchor".into();
                    } else {
                        self.finish_joint(endpoint);
                    }
                }
            }
        }
    }

    fn show_settings(&mut self, context: &egui::Context) {
        let mut open = self.show_settings;
        egui::Window::new(RichText::new("Settings").color(Color32::WHITE))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_rect(Rect::from_center_size(
                context.content_rect().center(),
                egui::vec2(340.0, 600.0),
            ))
            .show(context, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                ui.checkbox(&mut self.show_inspector, "Show inspector");
                ui.horizontal(|ui| {
                    ui.label("Font size");
                    ui.add(egui::Slider::new(&mut self.font_size_draft, 12.0..=24.0).suffix(" px"));
                });
                ui.horizontal(|ui| {
                    ui.label("Button color");
                    ui.color_edit_button_srgba_unmultiplied(&mut self.button_color_draft);
                });
                ui.separator();
                let mut scene_changed = false;
                ui.label("Physics accuracy");
                ui.horizontal(|ui| {
                    ui.label("Solver iterations");
                    scene_changed |= ui
                        .add(egui::DragValue::new(&mut self.scene.solver_iterations).range(1..=64))
                        .on_hover_text("Refine contacts and constraints for non-spring bodies. Spring forces stay at one iteration; connected islands use the highest request.")
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Physics substeps");
                    scene_changed |= ui
                        .add(egui::DragValue::new(&mut self.scene.substeps).range(1..=16))
                        .on_hover_text("Divide each 120 Hz step into smaller integration intervals")
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Length unit");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.length_unit)
                                .range(0.001..=1000.0)
                                .speed(0.01)
                                .suffix(" units/m"),
                        )
                        .on_hover_text(
                            "Scale Rapier's tolerances; does not resize objects or convert units",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Internal PGS iterations");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.num_internal_pgs_iterations)
                                .range(1..=64),
                        )
                        .on_hover_text(
                            "Projected Gauss-Seidel passes within each solver iteration",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Stabilization iterations");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(
                                &mut self.scene.num_internal_stabilization_iterations,
                            )
                            .range(0..=64),
                        )
                        .on_hover_text(
                            "Unbiased relaxation passes per solver iteration; 0 disables them",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Max CCD substeps");
                    scene_changed |= ui
                        .add(egui::DragValue::new(&mut self.scene.max_ccd_substeps).range(0..=64))
                        .on_hover_text(
                            "Limit collision motion-clamping substeps; 0 disables all CCD. Separate from physics substeps.",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Prediction distance");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.normalized_prediction_distance)
                                .range(0.0..=1.0)
                                .speed(0.001)
                                .max_decimals(3),
                        )
                        .on_hover_text(
                            "Predictive contact distance, normalized and scaled by length unit",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Allowed linear error");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.normalized_allowed_linear_error)
                                .range(0.0..=0.1)
                                .speed(0.0001)
                                .max_decimals(5),
                        )
                        .on_hover_text(
                            "Geometric contact error tolerance, scaled by length unit; default 0.005",
                        )
                        .changed();
                });
                ui.separator();
                ui.label("Liquid (Salva)");
                ui.horizontal(|ui| {
                    ui.label("Liquid worker threads");
                    let max_threads = std::thread::available_parallelism()
                        .map_or(64, |count| count.get().min(64) as u32);
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.liquid_threads)
                                .range(1..=max_threads),
                        )
                        .on_hover_text(
                            "Threads used for liquid regions with at least 900 particles. Prefer no more than your physical CPU core count; more threads can be slower.",
                        )
                        .changed()
                    {
                        self.physics.set_liquid_threads(self.liquid_threads);
                        self.save_preferences();
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("Boundary force coefficient");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.fluid_boundary_force_coefficient)
                                .range(0.0..=1.0)
                                .speed(0.01)
                                .max_decimals(2),
                        )
                        .on_hover_text(
                            "Scale liquid impulses on rigid bodies; try 0.1–0.25 to calm light objects",
                        )
                        .changed();
                });
                ui.label("DFSPH pressure solver");
                ui.horizontal(|ui| {
                    ui.label("Min pressure iterations");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.fluid_min_pressure_iterations)
                                .range(1..=self.scene.fluid_max_pressure_iterations),
                        )
                        .on_hover_text(
                            "Minimum density-pressure passes per liquid step; increase this if liquid surfaces oscillate",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Max pressure iterations");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.fluid_max_pressure_iterations)
                                .range(self.scene.fluid_min_pressure_iterations..=80),
                        )
                        .on_hover_text(
                            "Maximum density-pressure passes; higher limits improve convergence at extra CPU cost",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Max density error");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.fluid_max_density_error)
                                .range(0.0..=0.5)
                                .speed(0.001)
                                .max_decimals(4),
                        )
                        .on_hover_text(
                            "Average relative density-error tolerance; 0.05 means 5%. Smaller values are more accurate",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Min divergence iterations");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.fluid_min_divergence_iterations)
                                .range(1..=self.scene.fluid_max_divergence_iterations),
                        )
                        .on_hover_text(
                            "Minimum divergence-free passes per liquid step; increase this to reduce coherent oscillations",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Max divergence iterations");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.fluid_max_divergence_iterations)
                                .range(self.scene.fluid_min_divergence_iterations..=80),
                        )
                        .on_hover_text(
                            "Maximum divergence-free passes; higher limits improve convergence at extra CPU cost",
                        )
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Max divergence error");
                    scene_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.scene.fluid_max_divergence_error)
                                .range(0.0..=2.0)
                                .speed(0.001)
                                .max_decimals(4),
                        )
                        .on_hover_text(
                            "Average divergence-error tolerance as a percentage; smaller values are more accurate",
                        )
                        .changed();
                });
                if ui.button("Reset physics defaults").clicked() {
                    self.scene.solver_iterations = 3;
                    self.scene.substeps = 3;
                    self.scene.length_unit = 1.0;
                    self.scene.num_internal_pgs_iterations = 1;
                    self.scene.num_internal_stabilization_iterations = 1;
                    self.scene.max_ccd_substeps = 1;
                    self.scene.normalized_prediction_distance = 0.0;
                    self.scene.normalized_allowed_linear_error = 0.0001;
                    self.scene.fluid_particle_radius = 0.04;
                    self.scene.fluid_boundary_force_coefficient = 1.0;
                    self.scene.fluid_min_pressure_iterations = 1;
                    self.scene.fluid_max_pressure_iterations = 50;
                    self.scene.fluid_max_density_error = 0.05;
                    self.scene.fluid_min_divergence_iterations = 1;
                    self.scene.fluid_max_divergence_iterations = 50;
                    self.scene.fluid_max_divergence_error = 0.1;
                    self.liquid_threads = 4;
                    self.physics.set_liquid_threads(self.liquid_threads);
                    scene_changed = true;
                }
                ui.separator();
                {
                    let mut enabled = self.scene.kill_radius.is_some();
                    if ui.checkbox(&mut enabled, "Remove distant bodies").changed() {
                        self.scene.kill_radius = enabled.then_some(300.0);
                        scene_changed = true;
                    }
                    if let Some(radius) = &mut self.scene.kill_radius {
                        ui.horizontal(|ui| {
                            ui.label("Kill radius");
                            scene_changed |= ui
                                .add(
                                    egui::DragValue::new(radius)
                                        .speed(1.0)
                                        .range(1.0..=100000.0)
                                        .suffix(" m"),
                                )
                                .changed();
                        });
                        ui.label("Body centers beyond this distance are removed.");
                    }
                }
                if scene_changed {
                    self.dirty = true;
                    self.preferred_solver_iterations = self.scene.solver_iterations;
                    self.preferred_substeps = self.scene.substeps;
                    self.preferred_length_unit = self.scene.length_unit;
                    self.preferred_internal_pgs_iterations =
                        self.scene.num_internal_pgs_iterations;
                    self.preferred_internal_stabilization_iterations =
                        self.scene.num_internal_stabilization_iterations;
                    self.preferred_max_ccd_substeps = self.scene.max_ccd_substeps;
                    self.preferred_prediction_distance = self.scene.normalized_prediction_distance;
                    self.preferred_allowed_linear_error =
                        self.scene.normalized_allowed_linear_error;
                    self.preferred_fluid_particle_radius = self.scene.fluid_particle_radius;
                    self.preferred_fluid_boundary_force_coefficient =
                        self.scene.fluid_boundary_force_coefficient;
                    self.preferred_fluid_min_pressure_iterations =
                        self.scene.fluid_min_pressure_iterations;
                    self.preferred_fluid_max_pressure_iterations =
                        self.scene.fluid_max_pressure_iterations;
                    self.preferred_fluid_max_density_error = self.scene.fluid_max_density_error;
                    self.preferred_fluid_min_divergence_iterations =
                        self.scene.fluid_min_divergence_iterations;
                    self.preferred_fluid_max_divergence_iterations =
                        self.scene.fluid_max_divergence_iterations;
                    self.preferred_fluid_max_divergence_error =
                        self.scene.fluid_max_divergence_error;
                    self.save_preferences();
                    self.rebuild_after_edit();
                }
                });
            });
        self.show_settings = open;
    }

    fn show_help(&mut self, context: &egui::Context) {
        let mut open = self.show_help;
        egui::Window::new(RichText::new("Quick start & shortcuts").color(Color32::WHITE))
            .open(&mut open)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .default_width(470.0)
            .show(context, |ui| {
                ui.heading("Make your first experiment");
                ui.label("1. Choose Box, Disk, or Polygon and draw on the canvas.");
                ui.label("2. Press Play or Space. Drag a moving body to apply a spring-like force.");
                ui.label("3. Pause to edit the current setup; Play resumes from your changes.");
                ui.label("4. Undo and redo move through edits and paused simulation states.");
                ui.label("5. Reset always returns to the original pre-simulation setup.");
                ui.label("Drag empty space to select multiple objects. Drag a selected group while paused to move it together.");
                ui.label("Use Resize (R) to drag side/corner handles or the outer rotation handle.");
                ui.separator();
                egui::Grid::new("shortcuts").num_columns(2).show(ui, |ui| {
                    for (key, action) in [
                        (
                            "V / R / B / D / P / A / S / G / T / L",
                            "Select / Resize / Box / Disk / Polygon / Axle / Spring / Glue / Tracer / Liquid",
                        ),
                        ("Space", "Play or pause"),
                        ("Ctrl+click", "Add or remove an object from the selection"),
                        ("Delete", "Delete selected objects"),
                        ("Ctrl+D", "Duplicate selected objects to the right"),
                        ("Ctrl+Z / Ctrl+Shift+Z", "Undo / redo edits and paused states"),
                        ("Ctrl+N / Ctrl+O / Ctrl+S", "New / open / save"),
                        ("Mouse wheel", "Zoom at pointer"),
                        ("Right mouse drag", "Pan"),
                        (
                            "Right click object",
                            "Reorder / Carve out / Duplicate / Delete / Freeze selection",
                        ),
                        ("Escape / Enter", "Cancel / finish polygon"),
                    ] {
                        ui.label(RichText::new(key).monospace());
                        ui.label(action);
                        ui.end_row();
                    }
                });
                ui.separator();
                ui.label("World units are meters, kilograms, and seconds. Enable CCD on small, fast bodies to reduce tunneling.");
            });
        self.show_help = open;
    }

    fn show_unsaved(&mut self, context: &egui::Context) {
        if self.pending.is_none() {
            return;
        }
        egui::Window::new(RichText::new("Unsaved changes").color(Color32::WHITE))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(context, |ui| {
                ui.label("Save the current scene before continuing?");
                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    if ui.button("Save").clicked()
                        && self.save(false)
                        && let Some(action) = self.pending.take()
                    {
                        self.perform_action(action);
                    }
                    if ui.button("Discard").clicked()
                        && let Some(action) = self.pending.take()
                    {
                        self.perform_action(action);
                    }
                    if ui.button("Cancel").clicked() {
                        self.pending = None;
                    }
                });
            });
    }
}

impl eframe::App for SandboxApp {
    fn logic(&mut self, context: &egui::Context, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let frame_time = now.duration_since(self.last_frame).as_secs_f32();
        self.last_frame = now;
        if frame_time > 0.0 {
            self.fps += (1.0 / frame_time - self.fps) * 0.05;
        }
        if self.running {
            let scene = &mut self.scene;
            let physics = &mut self.physics;
            let drag = self.drag.as_ref().map(|drag| MouseDrag {
                body: drag.body,
                local_anchor: drag.local_anchor,
                target: self.tool_state.current.unwrap_or_else(|| {
                    scene
                        .body(drag.body)
                        .map_or(Vec2::ZERO, |body| body.position)
                }),
            });
            let plots = &mut self.plots;
            let traces = &mut self.traces;
            let mut sample_time = self.clock.simulation_time;
            let mut removed = 0;
            self.clock.advance(frame_time, self.speed, || {
                removed += physics.step(scene, drag);
                sample_time += f64::from(crate::physics::FIXED_DT);
                plotting::record_plots(plots, physics, sample_time);
                traces::record_traces(traces, scene, physics, sample_time);
            });
            self.physics
                .sync_scene(&mut self.scene, self.clock.interpolation());
            self.finish_culling(removed);
            context.request_repaint_after(Duration::from_millis(8));
        }
        self.handle_keyboard(context);
        if let Some(maximized) = context.input(|input| input.viewport().maximized) {
            self.window_maximized = maximized;
        }
        if !self.window_maximized {
            let size = context.content_rect().size();
            if size.x >= 900.0 && size.y >= 600.0 {
                self.normal_window_size = size.into();
            }
        }
        if self.dirty && self.last_recovery.elapsed() >= Duration::from_secs(5) {
            self.save_recovery_snapshot();
            self.last_recovery = Instant::now();
        }
        if context.input(|input| input.viewport().close_requested()) {
            self.save_preferences();
            if self.dirty {
                self.save_recovery_snapshot();
            } else {
                scene_io::clear_recovery();
            }
        }
        let title = format!(
            "{}{} — Mechanica",
            self.scene.name,
            if self.dirty { " *" } else { "" }
        );
        if self.last_title != title {
            context.send_viewport_cmd(ViewportCommand::Title(title.clone()));
            self.last_title = title;
        }
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let context = ui.ctx().clone();
        let bounds = ui.max_rect();
        let top_height = 20.0 + self.font_size * 1.5;
        let bottom_height = 20.0 + self.font_size * 1.5;
        let rail_width = 28.0;
        let divider_width = 6.0;
        let available_width = (bounds.width() - rail_width - divider_width).max(0.0);
        let max_inspector_width = available_width * 0.65;
        let inspector_width = self
            .inspector_width
            .clamp(220.0_f32.min(max_inspector_width), max_inspector_width);
        let openness = context.animate_bool_with_time(
            egui::Id::unique("inspector_visibility"),
            self.show_inspector,
            0.2,
        );
        let visible_width = inspector_width * openness;
        let visible_divider_width = divider_width * openness;
        let top = Rect::from_min_max(
            bounds.min,
            Pos2::new(bounds.right(), bounds.top() + top_height),
        );
        let bottom = Rect::from_min_max(
            Pos2::new(bounds.left(), bounds.bottom() - bottom_height),
            bounds.max,
        );
        let rail = Rect::from_min_max(
            Pos2::new(bounds.right() - rail_width, top.bottom()),
            Pos2::new(bounds.right(), bottom.top()),
        );
        let inspector = Rect::from_min_max(
            Pos2::new(rail.left() - visible_width, top.bottom()),
            Pos2::new(rail.left(), bottom.top()),
        );
        let divider = Rect::from_min_max(
            Pos2::new(inspector.left() - visible_divider_width, top.bottom()),
            Pos2::new(inspector.left(), bottom.top()),
        );
        let canvas = Rect::from_min_max(
            Pos2::new(bounds.left(), top.bottom()),
            Pos2::new(divider.left(), bottom.top()),
        );
        let panel_color = Color32::from_rgb(35, 40, 47);
        ui.painter().rect_filled(top, 0.0, panel_color);
        ui.painter().rect_filled(bottom, 0.0, panel_color);
        ui.painter().rect_filled(rail, 0.0, panel_color);
        ui.scope_builder(
            egui::UiBuilder::new()
                .max_rect(top.shrink2(egui::vec2(8.0, 6.0)))
                .id_salt("toolbar"),
            |ui| self.show_menu_and_tools(ui),
        );
        if openness > 0.0001 {
            ui.painter().rect_filled(inspector, 0.0, panel_color);
            ui.painter().rect_filled(divider, 0.0, panel_color);
            if openness > 0.999 {
                let response = ui.allocate_rect(divider, Sense::drag());
                if response.hovered() || response.dragged() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                }
                if response.dragged() {
                    let delta = ui.ctx().input(|input| input.pointer.delta().x);
                    self.inspector_width = (self.inspector_width - delta)
                        .clamp(220.0_f32.min(max_inspector_width), max_inspector_width);
                }
                if response.drag_stopped() {
                    self.save_preferences();
                }
            }
            let content_offset = inspector_width - visible_width;
            let content = Rect::from_min_max(
                Pos2::new(inspector.left(), top.bottom()),
                Pos2::new(rail.left() + content_offset, bottom.top()),
            );
            ui.scope_builder(
                egui::UiBuilder::new()
                    .max_rect(content.shrink2(egui::vec2(8.0, 6.0)))
                    .id_salt("inspector"),
                |ui| {
                    ui.set_clip_rect(inspector);
                    if openness <= 0.999 {
                        ui.disable();
                    }
                    self.show_inspector(ui);
                },
            );
        }
        ui.scope_builder(
            egui::UiBuilder::new()
                .max_rect(rail)
                .id_salt("inspector_rail"),
            |ui| {
                let label = if self.show_inspector { "▶" } else { "◀" };
                let tooltip = if self.show_inspector {
                    "Hide inspector"
                } else {
                    "Show inspector"
                };
                let button = Rect::from_center_size(rail.center(), egui::vec2(24.0, 38.0));
                if ui
                    .put(button, egui::Button::new(label))
                    .on_hover_text(tooltip)
                    .clicked()
                {
                    self.show_inspector = !self.show_inspector;
                }
            },
        );
        ui.scope_builder(
            egui::UiBuilder::new()
                .max_rect(bottom.shrink2(egui::vec2(8.0, 6.0)))
                .id_salt("simulation"),
            |ui| self.show_simulation_controls(ui),
        );
        ui.scope_builder(
            egui::UiBuilder::new().max_rect(canvas).id_salt("canvas"),
            |ui| {
                self.show_canvas(ui);
            },
        );
        self.show_settings(&context);
        self.show_help(&context);
        self.show_unsaved(&context);
        if let Some(status) = plot::show(
            &context,
            &self.scene,
            &mut self.plots,
            self.clock.simulation_time,
        ) {
            self.status = status;
        }
        if !context.input(|input| input.pointer.primary_down())
            && self.font_size_draft != self.font_size
        {
            self.font_size = self.font_size_draft;
            Self::apply_font_size(&context, self.font_size);
            self.save_preferences();
        }
        if !context.input(|input| input.pointer.primary_down())
            && self.button_color_draft != self.button_color
        {
            self.button_color = self.button_color_draft;
            Self::apply_button_color(&context, self.button_color);
            self.save_preferences();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_app(bodies: Vec<Body>) -> SandboxApp {
        let defaults = Scene::default();
        let scene = Scene {
            bodies,
            ..defaults.clone()
        };
        let physics = Physics::new(&scene);
        SandboxApp {
            scene,
            physics,
            history: History::default(),
            plots: HashMap::new(),
            traces: HashMap::new(),
            liquid_cache: renderer::LiquidSurfaceCache::default(),
            preferred_solver_iterations: defaults.solver_iterations,
            preferred_substeps: defaults.substeps,
            preferred_length_unit: defaults.length_unit,
            preferred_internal_pgs_iterations: defaults.num_internal_pgs_iterations,
            preferred_internal_stabilization_iterations: defaults
                .num_internal_stabilization_iterations,
            preferred_max_ccd_substeps: defaults.max_ccd_substeps,
            preferred_prediction_distance: defaults.normalized_prediction_distance,
            preferred_allowed_linear_error: defaults.normalized_allowed_linear_error,
            preferred_fluid_particle_radius: defaults.fluid_particle_radius,
            preferred_fluid_boundary_force_coefficient: defaults.fluid_boundary_force_coefficient,
            preferred_fluid_min_pressure_iterations: defaults.fluid_min_pressure_iterations,
            preferred_fluid_max_pressure_iterations: defaults.fluid_max_pressure_iterations,
            preferred_fluid_max_density_error: defaults.fluid_max_density_error,
            preferred_fluid_min_divergence_iterations: defaults.fluid_min_divergence_iterations,
            preferred_fluid_max_divergence_iterations: defaults.fluid_max_divergence_iterations,
            preferred_fluid_max_divergence_error: defaults.fluid_max_divergence_error,
            liquid_threads: 4,
            camera: Camera::from(crate::model::CameraState {
                center: Vec2::ZERO,
                pixels_per_meter: 50.0,
            }),
            tool: Tool::Select,
            tool_state: ToolState::default(),
            selected: Vec::new(),
            drag: None,
            selection_drag: None,
            resize_drag: None,
            experiment: None,
            running: false,
            speed: 1.0,
            clock: SimulationClock::default(),
            current_file: None,
            dirty: false,
            status: String::new(),
            show_grid: false,
            snap: false,
            show_inspector: true,
            inspector_width: 383.91797,
            inspector_drag_edit: false,
            font_size: 20.0,
            font_size_draft: 20.0,
            button_color: [73, 73, 73, 255],
            button_color_draft: [73, 73, 73, 255],
            normal_window_size: [1280.0, 800.0],
            window_maximized: false,
            show_settings: false,
            show_help: false,
            pending: None,
            last_frame: Instant::now(),
            last_recovery: Instant::now(),
            last_title: String::new(),
            fps: 60.0,
        }
    }

    fn run_canvas(
        app: &mut SandboxApp,
        context: &egui::Context,
        events: Vec<egui::Event>,
    ) -> egui::FullOutput {
        let viewport = Rect::from_min_size(Pos2::ZERO, egui::vec2(400.0, 300.0));
        let mut output = context.run_ui(
            egui::RawInput {
                screen_rect: Some(viewport),
                events,
                ..Default::default()
            },
            |ui| {
                ui.scope_builder(
                    egui::UiBuilder::new()
                        .max_rect(viewport)
                        .id_salt("test_canvas"),
                    |ui| app.show_canvas(ui),
                );
            },
        );
        output.textures_delta.clear();
        output
    }

    fn run_inspector(
        app: &mut SandboxApp,
        context: &egui::Context,
        events: Vec<egui::Event>,
    ) -> egui::FullOutput {
        let viewport = Rect::from_min_size(Pos2::ZERO, egui::vec2(400.0, 900.0));
        let mut output = context.run_ui(
            egui::RawInput {
                screen_rect: Some(viewport),
                events,
                ..Default::default()
            },
            |ui| app.show_inspector(ui),
        );
        output.textures_delta.clear();
        output
    }

    fn pointer_button(position: Pos2, pressed: bool) -> egui::Event {
        egui::Event::PointerButton {
            pos: position,
            button: PointerButton::Secondary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        }
    }

    fn primary_button(position: Pos2, pressed: bool) -> egui::Event {
        egui::Event::PointerButton {
            pos: position,
            button: PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        }
    }

    fn ctrl_primary_button(position: Pos2, pressed: bool) -> egui::Event {
        egui::Event::PointerButton {
            pos: position,
            button: PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::CTRL,
        }
    }

    fn shape_contains_text(shape: &egui::Shape, text: &str) -> bool {
        match shape {
            egui::Shape::Text(shape) => shape.galley.text().contains(text),
            egui::Shape::Vec(shapes) => shapes.iter().any(|shape| shape_contains_text(shape, text)),
            _ => false,
        }
    }

    fn output_contains_text(output: &egui::FullOutput, text: &str) -> bool {
        output
            .shapes
            .iter()
            .any(|shape| shape_contains_text(&shape.shape, text))
    }

    fn assert_selection_menu(output: &egui::FullOutput) {
        for label in ["Duplicate", "Delete", "Freeze"] {
            assert!(
                output_contains_text(output, label),
                "missing selection menu item {label}"
            );
        }
    }

    #[test]
    fn z_reordering_is_one_step_and_preserves_history() {
        let first = Body::new(1, Shape::Circle { radius: 1.0 }, Vec2::ZERO);
        let second = Body::new(2, Shape::Circle { radius: 1.0 }, Vec2::ZERO);
        let mut app = test_app(vec![first, second]);
        app.selected = vec![1];
        app.move_selected_z(true);
        assert_eq!(
            app.scene
                .bodies
                .iter()
                .map(|body| body.id)
                .collect::<Vec<_>>(),
            [2, 1]
        );
        assert_eq!(app.scene.hit_test(Vec2::ZERO), Some(1));
        assert!(app.dirty);

        app.undo();
        assert_eq!(
            app.scene
                .bodies
                .iter()
                .map(|body| body.id)
                .collect::<Vec<_>>(),
            [1, 2]
        );
        assert_eq!(app.scene.hit_test(Vec2::ZERO), Some(2));
        app.redo();
        assert_eq!(
            app.scene
                .bodies
                .iter()
                .map(|body| body.id)
                .collect::<Vec<_>>(),
            [2, 1]
        );

        app.move_selected_z(true);
        app.undo();
        assert_eq!(
            app.scene
                .bodies
                .iter()
                .map(|body| body.id)
                .collect::<Vec<_>>(),
            [1, 2]
        );
        app.redo();
        app.move_selected_z(false);
        assert_eq!(
            app.scene
                .bodies
                .iter()
                .map(|body| body.id)
                .collect::<Vec<_>>(),
            [1, 2]
        );
        assert!(app.history.can_undo());
    }

    #[test]
    fn carve_preserves_cutter_and_supports_undo_and_no_overlap() {
        let target = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(1.0, 1.0),
            },
            Vec2::ZERO,
        );
        let cutter = Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(0.0, 1.0));
        let mut app = test_app(vec![target, cutter]);
        app.selected = vec![2];
        app.carve_selected();

        assert!(app.scene.body(2).is_some());
        assert!(matches!(
            app.scene.body(1).unwrap().shape,
            Shape::Polygon { .. }
        ));
        assert_eq!(app.selected, vec![1]);
        assert!(app.dirty);
        assert!(app.history.can_undo());

        app.undo();
        assert!(app.scene.body(2).is_some());
        assert!(matches!(
            app.scene.body(1).unwrap().shape,
            Shape::Box { .. }
        ));
        app.redo();
        assert!(app.scene.body(2).is_some());
        assert!(matches!(
            app.scene.body(1).unwrap().shape,
            Shape::Polygon { .. }
        ));

        let target = Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        let cutter = Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(10.0, 0.0));
        let mut app = test_app(vec![target, cutter]);
        app.selected = vec![2];
        app.carve_selected();
        assert_eq!(app.scene.bodies.len(), 2);
        assert!(!app.history.can_undo());
        assert!(!app.dirty);
    }

    #[test]
    fn selection_menu_persists_and_empty_space_does_not_open_it() {
        let mut app = test_app(vec![Body::new(
            1,
            Shape::Circle { radius: 0.5 },
            Vec2::ZERO,
        )]);
        let context = egui::Context::default();
        let body = Pos2::new(200.0, 150.0);
        run_canvas(&mut app, &context, vec![egui::Event::PointerMoved(body)]);
        run_canvas(&mut app, &context, vec![pointer_button(body, true)]);
        run_canvas(&mut app, &context, vec![pointer_button(body, false)]);
        assert_eq!(app.selected, vec![1]);

        let idle = run_canvas(&mut app, &context, vec![]);
        assert_selection_menu(&idle);
        assert!(output_contains_text(&idle, "Carve out"));
        assert!(output_contains_text(&idle, "Move forward"));
        assert!(output_contains_text(&idle, "Move backward"));

        let empty = Pos2::new(20.0, 20.0);
        run_canvas(&mut app, &context, vec![egui::Event::PointerMoved(empty)]);
        run_canvas(&mut app, &context, vec![pointer_button(empty, true)]);
        let closed = run_canvas(&mut app, &context, vec![pointer_button(empty, false)]);
        assert!(!output_contains_text(&closed, "Duplicate"));
        let idle = run_canvas(&mut app, &context, vec![]);
        assert!(!output_contains_text(&idle, "Duplicate"));
    }

    #[test]
    fn right_click_preserves_the_selected_group() {
        let mut app = test_app(vec![
            Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO),
            Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(2.0, 0.0)),
        ]);
        app.selected = vec![1, 2];
        let context = egui::Context::default();
        let body = Pos2::new(200.0, 150.0);
        run_canvas(&mut app, &context, vec![egui::Event::PointerMoved(body)]);
        run_canvas(&mut app, &context, vec![pointer_button(body, true)]);
        run_canvas(&mut app, &context, vec![pointer_button(body, false)]);

        assert_eq!(app.selected, vec![1, 2]);
        let idle = run_canvas(&mut app, &context, vec![]);
        assert!(output_contains_text(&idle, "2 bodies selected"));
        assert_selection_menu(&idle);
        assert_selection_menu(&run_canvas(&mut app, &context, vec![]));
    }

    #[test]
    fn selection_click_preserves_redo_and_adds_no_undo_entry() {
        let mut app = test_app(vec![Body::new(
            1,
            Shape::Circle { radius: 0.5 },
            Vec2::ZERO,
        )]);
        app.selected = vec![1];
        app.record_edit();
        app.scene.body_mut(1).unwrap().position.x = 2.0;
        app.undo();
        assert_eq!(app.selected, vec![1]);
        assert!(!app.history.can_undo());
        assert!(app.history.can_redo());

        let context = egui::Context::default();
        let body = Pos2::new(200.0, 150.0);
        run_canvas(&mut app, &context, vec![egui::Event::PointerMoved(body)]);
        run_canvas(&mut app, &context, vec![primary_button(body, true)]);
        run_canvas(&mut app, &context, vec![primary_button(body, false)]);

        assert_eq!(app.selected, vec![1]);
        assert!(!app.history.can_undo());
        assert!(app.history.can_redo());
        app.redo();
        assert_eq!(app.scene.body(1).unwrap().position.x, 2.0);
        assert_eq!(app.selected, vec![1]);
        assert!(app.history.can_undo());
        assert!(!app.history.can_redo());
    }

    #[test]
    fn ctrl_click_toggles_multi_selection() {
        let mut app = test_app(vec![
            Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO),
            Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(2.0, 0.0)),
        ]);
        let context = egui::Context::default();
        let first = Pos2::new(200.0, 150.0);
        let second = Pos2::new(300.0, 150.0);
        click(&mut app, &context, first, false);
        assert_eq!(app.selected, vec![1]);

        click(&mut app, &context, second, true);
        assert_eq!(app.selected, vec![1, 2]);
        click(&mut app, &context, first, true);
        assert_eq!(app.selected, vec![2]);
        click(&mut app, &context, Pos2::new(20.0, 20.0), true);
        assert_eq!(app.selected, vec![2]);
        click(&mut app, &context, first, false);
        assert_eq!(app.selected, vec![1]);
        assert!(!app.history.can_undo());
        assert!(!app.history.can_redo());
    }

    #[test]
    fn resize_stays_active_when_selecting_objects_and_exits_on_sky() {
        let mut app = test_app(vec![
            Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO),
            Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(2.0, 0.0)),
        ]);
        let context = egui::Context::default();
        let first = Pos2::new(200.0, 150.0);
        let second = Pos2::new(300.0, 150.0);
        app.tool = Tool::Resize;

        click(&mut app, &context, first, false);
        assert_eq!(app.tool, Tool::Resize);
        assert_eq!(app.selected, vec![1]);
        click(&mut app, &context, second, false);
        assert_eq!(app.tool, Tool::Resize);
        assert_eq!(app.selected, vec![2]);

        click(&mut app, &context, Pos2::new(20.0, 20.0), false);
        assert_eq!(app.tool, Tool::Select);
        assert!(app.selected.is_empty());

        app.tool = Tool::Resize;
        app.selected = vec![1, 2];
        click(&mut app, &context, first, true);
        assert_eq!(app.tool, Tool::Resize);
        assert_eq!(app.selected, vec![2]);
        click(&mut app, &context, Pos2::new(20.0, 20.0), true);
        assert_eq!(app.tool, Tool::Select);
        assert_eq!(app.selected, vec![2]);
    }

    #[test]
    fn liquid_surface_click_selects_between_particles_and_delete_removes_it() {
        let mut app = test_app(Vec::new());
        let mut region = FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(0.16, 0.16)).unwrap();
        region.particles = vec![
            crate::model::FluidParticle {
                position: Vec2::new(-0.12, 0.0),
                velocity: Vec2::ZERO,
            },
            crate::model::FluidParticle {
                position: Vec2::new(0.12, 0.0),
                velocity: Vec2::ZERO,
            },
        ];
        app.scene.fluids.push(region);
        app.scene.fluid_particle_radius = 0.08;
        app.physics.rebuild(&app.scene);
        let context = egui::Context::default();

        click(&mut app, &context, Pos2::new(200.0, 150.0), false);
        assert_eq!(app.selected, vec![1]);
        assert!(app.drag.is_none());
        assert!(!app.history.can_undo());

        app.duplicate_selected();
        assert_eq!(app.scene.fluids.len(), 1);
        assert!(!app.history.can_undo());
        app.delete_selected();
        assert!(app.scene.fluids.is_empty());
        assert!(app.selected.is_empty());
    }

    fn type_restitution(app: &mut SandboxApp, context: &egui::Context, value: &str) {
        let position = Pos2::new(140.0, 365.0);
        run_inspector(app, context, vec![egui::Event::PointerMoved(position)]);
        run_inspector(app, context, vec![primary_button(position, true)]);
        run_inspector(app, context, vec![primary_button(position, false)]);
        run_inspector(
            app,
            context,
            vec![
                egui::Event::ModifiersChanged(egui::Modifiers::CTRL),
                egui::Event::Key {
                    key: egui::Key::A,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::CTRL,
                },
                egui::Event::Key {
                    key: egui::Key::A,
                    physical_key: None,
                    pressed: false,
                    repeat: false,
                    modifiers: egui::Modifiers::CTRL,
                },
                egui::Event::ModifiersChanged(egui::Modifiers::NONE),
                egui::Event::Text(value.into()),
                egui::Event::Key {
                    key: egui::Key::Enter,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        run_inspector(app, context, vec![]);
    }

    #[test]
    fn typed_restitution_edits_survive_paused_undo_and_redo() {
        let mut ground = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(5.0, 0.5),
            },
            Vec2::ZERO,
        );
        ground.body_type = crate::model::BodyType::Static;
        let mut app = test_app(vec![ground]);
        app.tool = Tool::Box;
        app.finish_drag_shape(Vec2::new(-0.5, 2.0), Vec2::new(0.5, 3.0), false);
        let id = app.selected[0];
        let initial_position = app.scene.body(id).unwrap().position;
        let context = egui::Context::default();

        type_restitution(&mut app, &context, "1");
        assert_eq!(app.scene.body(id).unwrap().restitution, 1.0);
        app.selected = vec![1];
        type_restitution(&mut app, &context, "1");
        assert_eq!(app.scene.body(1).unwrap().restitution, 1.0);

        app.play_pause();
        for _ in 0..60 {
            app.physics.step(&mut app.scene, None);
        }
        app.play_pause();
        app.undo();
        assert_eq!(app.scene.body(id).unwrap().position, initial_position);
        assert_eq!(app.scene.body(id).unwrap().restitution, 1.0);
        assert_eq!(app.scene.body(1).unwrap().restitution, 1.0);
        run_inspector(&mut app, &context, vec![]);

        app.undo();
        app.undo();
        assert_eq!(app.scene.body(id).unwrap().restitution, 0.1);
        assert_eq!(app.scene.body(1).unwrap().restitution, 0.1);
        assert_eq!(app.scene.body(id).unwrap().position, initial_position);

        app.redo();
        app.redo();
        app.redo();
        assert_eq!(app.scene.body(id).unwrap().restitution, 1.0);
        assert_eq!(app.scene.body(1).unwrap().restitution, 1.0);
        assert_ne!(app.scene.body(id).unwrap().position, initial_position);
        assert!(app.history.can_undo());
        assert!(!app.history.can_redo());
    }

    #[test]
    fn dragged_restitution_records_only_initial_and_final_values() {
        let mut app = test_app(vec![Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(0.5, 0.5),
            },
            Vec2::ZERO,
        )]);
        app.selected = vec![1];
        let context = egui::Context::default();
        let start = Pos2::new(140.0, 365.0);
        run_inspector(&mut app, &context, vec![]);
        run_inspector(&mut app, &context, vec![egui::Event::PointerMoved(start)]);
        run_inspector(&mut app, &context, vec![primary_button(start, true)]);

        let mut intermediate_values = Vec::new();
        for x in [145.0, 150.0, 160.0] {
            run_inspector(
                &mut app,
                &context,
                vec![egui::Event::PointerMoved(Pos2::new(x, start.y))],
            );
            intermediate_values.push(app.scene.body(1).unwrap().restitution);
        }
        let end = Pos2::new(160.0, start.y);
        run_inspector(&mut app, &context, vec![primary_button(end, false)]);
        let final_value = app.scene.body(1).unwrap().restitution;
        assert!(
            intermediate_values
                .windows(2)
                .any(|values| values[0] != values[1]),
            "values: {intermediate_values:?}"
        );
        assert_ne!(final_value, 0.1);

        app.undo();
        assert_eq!(app.scene.body(1).unwrap().restitution, 0.1);
        assert!(!app.history.can_undo());
        run_inspector(&mut app, &context, vec![]);

        app.redo();
        assert_eq!(app.scene.body(1).unwrap().restitution, final_value);
        assert!(app.history.can_undo());
        assert!(!app.history.can_redo());
    }

    #[test]
    fn paused_undo_restores_material_edits_and_positions() {
        let mut ground = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(5.0, 0.5),
            },
            Vec2::ZERO,
        );
        ground.body_type = crate::model::BodyType::Static;
        let mut app = test_app(vec![ground]);
        app.tool = Tool::Box;
        app.finish_drag_shape(Vec2::new(-0.5, 2.0), Vec2::new(0.5, 3.0), false);
        let id = app.selected[0];
        let initial_position = app.scene.body(id).unwrap().position;

        app.record_edit();
        app.scene.body_mut(id).unwrap().restitution = 1.0;
        app.rebuild_after_edit();
        app.record_edit();
        app.scene.body_mut(1).unwrap().restitution = 1.0;
        app.rebuild_after_edit();

        app.play_pause();
        for _ in 0..60 {
            app.physics.step(&mut app.scene, None);
        }
        assert_ne!(
            app.physics.rigid_body(id).unwrap().translation().y,
            initial_position.y
        );
        app.play_pause();

        app.undo();
        assert!(!app.running);
        assert_eq!(app.scene.body(id).unwrap().position, initial_position);
        assert_eq!(app.scene.body(id).unwrap().restitution, 1.0);
        assert_eq!(app.scene.body(1).unwrap().restitution, 1.0);

        app.undo();
        app.undo();
        assert_eq!(app.scene.body(id).unwrap().restitution, 0.1);
        assert_eq!(app.scene.body(1).unwrap().restitution, 0.1);
        assert_eq!(app.scene.body(id).unwrap().position, initial_position);

        app.redo();
        app.redo();
        app.redo();
        assert_eq!(app.scene.body(id).unwrap().restitution, 1.0);
        assert_eq!(app.scene.body(1).unwrap().restitution, 1.0);
        assert_ne!(app.scene.body(id).unwrap().position, initial_position);
        assert!(app.history.can_undo());
        assert!(!app.history.can_redo());
    }

    #[test]
    fn new_scene_uses_preferred_liquid_settings() {
        let mut app = test_app(Vec::new());
        app.preferred_fluid_particle_radius = 0.12;
        app.preferred_fluid_boundary_force_coefficient = 0.25;
        app.preferred_fluid_min_pressure_iterations = 2;
        app.preferred_fluid_max_pressure_iterations = 70;
        app.preferred_fluid_max_density_error = 0.01;
        app.preferred_fluid_min_divergence_iterations = 3;
        app.preferred_fluid_max_divergence_iterations = 60;
        app.preferred_fluid_max_divergence_error = 0.02;

        app.perform_action(PendingAction::New);

        assert_eq!(app.scene.fluid_particle_radius, 0.12);
        assert_eq!(app.scene.fluid_boundary_force_coefficient, 0.25);
        assert_eq!(app.scene.fluid_min_pressure_iterations, 2);
        assert_eq!(app.scene.fluid_max_pressure_iterations, 70);
        assert_eq!(app.scene.fluid_max_density_error, 0.01);
        assert_eq!(app.scene.fluid_min_divergence_iterations, 3);
        assert_eq!(app.scene.fluid_max_divergence_iterations, 60);
        assert_eq!(app.scene.fluid_max_divergence_error, 0.02);
    }

    #[test]
    fn fluid_creation_and_particle_motion_follow_history_and_reset() {
        let mut app = test_app(Vec::new());
        app.tool = Tool::Fluid;
        app.finish_fluid(Vec2::new(-2.0, 0.0), Vec2::new(-1.0, 1.0));

        assert_eq!(app.tool, Tool::Select);
        assert_eq!(app.scene.fluids.len(), 1);
        assert_eq!(app.selected, vec![app.scene.fluids[0].id]);
        assert!(!app.scene.fluids[0].particles.is_empty());
        assert!(app.history.can_undo());
        let original = app.scene.fluids[0].particles.clone();
        app.undo();
        assert!(app.scene.fluids.is_empty());
        app.redo();
        assert_eq!(app.scene.fluids[0].particles, original);

        app.single_step();
        assert_ne!(app.scene.fluids[0].particles, original);
        app.reset();
        assert_eq!(app.scene.fluids[0].particles, original);
    }

    fn click(app: &mut SandboxApp, context: &egui::Context, position: Pos2, ctrl: bool) {
        run_canvas(app, context, vec![egui::Event::PointerMoved(position)]);
        let event = if ctrl {
            ctrl_primary_button
        } else {
            primary_button
        };
        let modifiers = if ctrl {
            egui::Modifiers::CTRL
        } else {
            egui::Modifiers::NONE
        };
        run_canvas(
            app,
            context,
            vec![
                egui::Event::ModifiersChanged(modifiers),
                event(position, true),
            ],
        );
        run_canvas(
            app,
            context,
            vec![
                egui::Event::ModifiersChanged(modifiers),
                event(position, false),
            ],
        );
    }
}
