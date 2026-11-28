mod app;
mod camera;
mod commands;
mod examples;
mod model;
mod physics;
mod plotting;
mod renderer;
mod scene_io;
mod tools;
mod traces;
mod ui;

use app::SandboxApp;

fn main() -> eframe::Result<()> {
    if std::env::args().any(|argument| argument == "--benchmark") {
        run_benchmark();
        return Ok(());
    }
    if std::env::args().any(|argument| argument == "--benchmark-liquid-scaling") {
        run_liquid_scaling_benchmark();
        return Ok(());
    }
    if std::env::args().any(|argument| argument == "--benchmark-attraction") {
        run_attraction_benchmark();
        return Ok(());
    }
    let preferences = scene_io::load_preferences();
    let icon = eframe::icon_data::from_png_bytes(include_bytes!("../logo/Mechanica_Logo.png"))
        .expect("embedded application icon must be a valid PNG");
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("Mechanica")
            .with_app_id("Mechanica")
            .with_icon(icon)
            .with_inner_size(preferences.window_size)
            .with_min_inner_size([900.0, 600.0])
            .with_maximized(preferences.maximized),
        ..Default::default()
    };
    eframe::run_native(
        "Mechanica",
        options,
        Box::new(|context| Ok(Box::new(SandboxApp::new(context)))),
    )
}

fn run_benchmark() {
    let stress = examples::stress();
    let mut current = stress.clone();
    let defaults = model::Scene::default();
    current.solver_iterations = defaults.solver_iterations;
    current.substeps = defaults.substeps;
    current.length_unit = defaults.length_unit;
    current.num_internal_pgs_iterations = defaults.num_internal_pgs_iterations;
    current.num_internal_stabilization_iterations = defaults.num_internal_stabilization_iterations;
    current.max_ccd_substeps = defaults.max_ccd_substeps;
    current.normalized_prediction_distance = defaults.normalized_prediction_distance;
    current.normalized_allowed_linear_error = defaults.normalized_allowed_linear_error;

    let stress_ms = benchmark_case("Stress scene settings", stress);
    let current_ms = benchmark_case("Current app defaults", current);
    println!(
        "Relative cost (current defaults / stress settings): {:.2}×",
        current_ms / stress_ms
    );
    fluid_benchmark_case("Coupled liquid tank", examples::fluid_tank());
    fluid_benchmark_case("Coupled liquid ground", examples::fluid_ground());
    fluid_benchmark_case("Coupled liquid stress", examples::fluid_stress());
}

fn run_liquid_scaling_benchmark() {
    let radius = model::Scene::default().fluid_particle_radius;
    let spacing = radius * 2.0;
    for rows in [1, 2, 4, 8, 12, 16, 20, 24, 32, 40, 48, 64, 96] {
        let fluid_top = 0.5 + rows as f32 * spacing + 0.0001;
        let scene =
            examples::fluid_tank_scene("Liquid Scaling", 8.0, fluid_top + 0.5, fluid_top, 0);
        fluid_benchmark_case("Liquid scaling", scene);
    }
}

fn run_attraction_benchmark() {
    let radius = model::Scene::default().fluid_particle_radius;
    let fluid_top = 0.5 + 45.0 * radius * 2.0 + 0.0001;
    for source_count in [1, 4] {
        let mut scene =
            examples::fluid_tank_scene("Liquid Attraction", 8.0, fluid_top + 3.0, fluid_top, 0);
        scene.gravitational_constant = 0.001;
        for index in 0..source_count {
            let mut source = model::Body::new(
                scene.next_id(),
                model::Shape::Circle { radius: 0.4 },
                model::Vec2::new(
                    (index as f32 - (source_count - 1) as f32 * 0.5) * 2.0,
                    fluid_top + 1.5,
                ),
            );
            source.name = "Attractor".into();
            source.body_type = model::BodyType::Static;
            source.density = 10000.0;
            source.attraction = true;
            scene.bodies.push(source);
        }
        fluid_benchmark_case("Liquid attraction", scene);
    }
}

fn fluid_benchmark_case(label: &str, mut scene: model::Scene) {
    let mut physics = physics::Physics::new(&scene);
    let particles = scene
        .fluids
        .iter()
        .map(|fluid| fluid.particles.len())
        .sum::<usize>();
    let steps = 120;
    let start = std::time::Instant::now();
    for _ in 0..steps {
        physics.step(&mut scene, None);
    }
    let elapsed = start.elapsed();
    physics.sync_scene(&mut scene, 1.0);
    assert!(
        scene
            .fluids
            .iter()
            .flat_map(|fluid| &fluid.particles)
            .all(|particle| particle.position.is_finite() && particle.velocity.is_finite())
    );
    let milliseconds_per_step = elapsed.as_secs_f64() * 1000.0 / steps as f64;
    println!(
        "{label}: {} bodies, {particles} particles, {steps} fixed steps: {:.2} ms total, {milliseconds_per_step:.3} ms/step ({:.1} simulated seconds)",
        scene.bodies.len(),
        elapsed.as_secs_f64() * 1000.0,
        steps as f64 * physics::FIXED_DT as f64,
    );
}

fn benchmark_case(label: &str, mut scene: model::Scene) -> f64 {
    let mut physics = physics::Physics::new(&scene);
    let steps = 600;
    let start = std::time::Instant::now();
    for _ in 0..steps {
        physics.step(&mut scene, None);
    }
    let elapsed = start.elapsed();
    assert!(
        physics
            .world
            .bodies
            .iter()
            .all(|(_, body)| body.translation().is_finite())
    );
    let milliseconds_per_step = elapsed.as_secs_f64() * 1000.0 / steps as f64;
    println!(
        "{label}: {} bodies, {steps} fixed steps: {:.2} ms total, {milliseconds_per_step:.3} ms/step ({:.1} simulated seconds)",
        scene.bodies.len(),
        elapsed.as_secs_f64() * 1000.0,
        steps as f64 * physics::FIXED_DT as f64,
    );
    milliseconds_per_step
}
