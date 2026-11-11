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
    let preferences = scene_io::load_preferences();
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("Physics Sandbox")
            .with_inner_size(preferences.window_size)
            .with_min_inner_size([900.0, 600.0])
            .with_maximized(preferences.maximized),
        ..Default::default()
    };
    eframe::run_native(
        "Physics Sandbox",
        options,
        Box::new(|context| Ok(Box::new(SandboxApp::new(context)))),
    )
}

fn run_benchmark() {
    let mut scene = examples::stress();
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
    println!(
        "{} bodies, {steps} fixed steps: {:.2} ms total, {:.3} ms/step ({:.1} simulated seconds)",
        scene.bodies.len(),
        elapsed.as_secs_f64() * 1000.0,
        elapsed.as_secs_f64() * 1000.0 / steps as f64,
        steps as f64 * physics::FIXED_DT as f64,
    );
}
