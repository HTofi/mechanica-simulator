use crate::model::Scene;
use std::fs::{self, File};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Preferences {
    pub font_size: f32,
    pub inspector_width: f32,
    pub window_size: [f32; 2],
    pub maximized: bool,
    pub button_color: [u8; 4],
    pub show_grid: bool,
    pub snap: bool,
    pub solver_iterations: u32,
    pub substeps: u32,
    pub length_unit: f32,
    pub num_internal_pgs_iterations: u32,
    pub num_internal_stabilization_iterations: u32,
    pub max_ccd_substeps: u32,
    pub normalized_prediction_distance: f32,
    pub normalized_allowed_linear_error: f32,
    pub fluid_particle_radius: f32,
    pub fluid_boundary_force_coefficient: f32,
    pub fluid_min_pressure_iterations: u32,
    pub fluid_max_pressure_iterations: u32,
    pub fluid_max_density_error: f32,
    pub fluid_min_divergence_iterations: u32,
    pub fluid_max_divergence_iterations: u32,
    pub fluid_max_divergence_error: f32,
    pub liquid_threads: u32,
}

impl Default for Preferences {
    fn default() -> Self {
        Self {
            font_size: 20.0,
            inspector_width: 372.92578,
            window_size: [1280.0, 800.0],
            maximized: true,
            button_color: [73, 73, 73, 255],
            show_grid: true,
            snap: false,
            solver_iterations: 8,
            substeps: 8,
            length_unit: 1.0,
            num_internal_pgs_iterations: 1,
            num_internal_stabilization_iterations: 1,
            max_ccd_substeps: 1,
            normalized_prediction_distance: 0.0,
            normalized_allowed_linear_error: 0.0001,
            fluid_particle_radius: 0.08,
            fluid_boundary_force_coefficient: 1.0,
            fluid_min_pressure_iterations: 1,
            fluid_max_pressure_iterations: 50,
            fluid_max_density_error: 0.05,
            fluid_min_divergence_iterations: 1,
            fluid_max_divergence_iterations: 50,
            fluid_max_divergence_error: 0.1,
            liquid_threads: 4,
        }
    }
}

pub fn load(path: &Path) -> Result<Scene, String> {
    let mut file =
        File::open(path).map_err(|error| format!("Could not open {}: {error}", path.display()))?;
    let metadata = file
        .metadata()
        .map_err(|error| format!("Could not inspect scene: {error}"))?;
    if metadata.len() > 32 * 1024 * 1024 {
        return Err("Scene files are limited to 32 MiB".into());
    }
    let mut contents = String::new();
    file.read_to_string(&mut contents)
        .map_err(|error| format!("Could not read scene: {error}"))?;
    let scene: Scene = serde_json::from_str(&contents)
        .map_err(|error| format!("Invalid scene format: {error}"))?;
    scene.validate()?;
    Ok(scene)
}

pub fn save(scene: &Scene, path: &Path) -> Result<(), String> {
    scene.validate()?;
    let json = serde_json::to_string_pretty(scene)
        .map_err(|error| format!("Could not encode scene: {error}"))?;
    atomic_write(path, json.as_bytes())
}

pub fn recovery_path() -> Option<PathBuf> {
    if let Some(state) = std::env::var_os("XDG_STATE_HOME") {
        return Some(PathBuf::from(state).join("physics-sandbox/recovery.json"));
    }
    std::env::var_os("HOME")
        .map(|home| PathBuf::from(home).join(".local/state/physics-sandbox/recovery.json"))
}

pub fn save_recovery(scene: &Scene) -> Result<(), String> {
    let path = recovery_path().ok_or("Could not determine the recovery directory")?;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)
            .map_err(|error| format!("Could not create recovery directory: {error}"))?;
    }
    save(scene, &path)
}

pub fn load_recovery() -> Option<Scene> {
    load(&recovery_path()?).ok()
}

pub fn clear_recovery() {
    if let Some(path) = recovery_path() {
        let _ = fs::remove_file(path);
    }
}

fn preferences_path() -> Option<PathBuf> {
    if let Some(state) = std::env::var_os("XDG_STATE_HOME") {
        return Some(PathBuf::from(state).join("physics-sandbox/preferences.json"));
    }
    std::env::var_os("HOME")
        .map(|home| PathBuf::from(home).join(".local/state/physics-sandbox/preferences.json"))
}

fn load_preferences_from(path: &Path) -> Option<Preferences> {
    let contents = fs::read_to_string(path).ok()?;
    let preferences: Preferences = serde_json::from_str(&contents).ok()?;
    (preferences.font_size.is_finite()
        && (12.0..=24.0).contains(&preferences.font_size)
        && preferences.inspector_width.is_finite()
        && (220.0..=10000.0).contains(&preferences.inspector_width)
        && (900.0..=16384.0).contains(&preferences.window_size[0])
        && (600.0..=16384.0).contains(&preferences.window_size[1])
        && (1..=64).contains(&preferences.solver_iterations)
        && (1..=16).contains(&preferences.substeps)
        && preferences.length_unit.is_finite()
        && preferences.length_unit > 0.0
        && (1..=64).contains(&preferences.num_internal_pgs_iterations)
        && (0..=64).contains(&preferences.num_internal_stabilization_iterations)
        && (0..=64).contains(&preferences.max_ccd_substeps)
        && preferences.normalized_prediction_distance.is_finite()
        && (0.0..=1.0).contains(&preferences.normalized_prediction_distance)
        && preferences.normalized_allowed_linear_error.is_finite()
        && (0.0..=0.1).contains(&preferences.normalized_allowed_linear_error)
        && preferences.fluid_particle_radius.is_finite()
        && (0.02..=0.25).contains(&preferences.fluid_particle_radius)
        && preferences.fluid_boundary_force_coefficient.is_finite()
        && (0.0..=1.0).contains(&preferences.fluid_boundary_force_coefficient)
        && (1..=80).contains(&preferences.fluid_min_pressure_iterations)
        && (1..=80).contains(&preferences.fluid_max_pressure_iterations)
        && preferences.fluid_min_pressure_iterations <= preferences.fluid_max_pressure_iterations
        && preferences.fluid_max_density_error.is_finite()
        && (0.0..=0.5).contains(&preferences.fluid_max_density_error)
        && (1..=80).contains(&preferences.fluid_min_divergence_iterations)
        && (1..=80).contains(&preferences.fluid_max_divergence_iterations)
        && preferences.fluid_min_divergence_iterations
            <= preferences.fluid_max_divergence_iterations
        && preferences.fluid_max_divergence_error.is_finite()
        && (0.0..=2.0).contains(&preferences.fluid_max_divergence_error)
        && (1..=64).contains(&preferences.liquid_threads))
    .then_some(preferences)
}

pub fn load_preferences() -> Preferences {
    preferences_path()
        .and_then(|path| load_preferences_from(&path))
        .unwrap_or_default()
}

fn save_preferences_to(path: &Path, preferences: &Preferences) -> Result<(), String> {
    let json = serde_json::to_string_pretty(preferences)
        .map_err(|error| format!("Could not encode preferences: {error}"))?;
    atomic_write(path, json.as_bytes())
}

pub fn save_preferences(preferences: &Preferences) -> Result<(), String> {
    let path = preferences_path().ok_or("Could not determine the preferences directory")?;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)
            .map_err(|error| format!("Could not create preferences directory: {error}"))?;
    }
    save_preferences_to(&path, preferences)
}

fn atomic_write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let parent = path.parent().unwrap_or_else(|| Path::new("."));
    if !parent.exists() {
        return Err(format!("Directory {} does not exist", parent.display()));
    }
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let file_name = path
        .file_name()
        .and_then(|name| name.to_str())
        .ok_or("Invalid scene file name")?;
    let temporary = parent.join(format!(".{file_name}.{}.{}.tmp", std::process::id(), nonce));
    let result = (|| {
        let mut file = File::create_new(&temporary)
            .map_err(|error| format!("Could not create temporary scene: {error}"))?;
        file.write_all(bytes)
            .map_err(|error| format!("Could not write scene: {error}"))?;
        file.sync_all()
            .map_err(|error| format!("Could not flush scene: {error}"))?;
        fs::rename(&temporary, path)
            .map_err(|error| format!("Could not replace {}: {error}", path.display()))?;
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(temporary);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Body, CameraState, Joint, JointKind, Shape, Tracer, Vec2};

    #[test]
    fn scene_round_trip() {
        let mut scene = Scene {
            sky_top: [20, 40, 80, 255],
            sky_bottom: [90, 120, 160, 255],
            gravitational_constant: 0.02,
            camera: Some(CameraState {
                center: Vec2::new(4.0, -2.0),
                pixels_per_meter: 240.0,
            }),
            solver_iterations: 12,
            substeps: 4,
            length_unit: 100.0,
            num_internal_pgs_iterations: 8,
            num_internal_stabilization_iterations: 2,
            max_ccd_substeps: 6,
            normalized_prediction_distance: 0.04,
            normalized_allowed_linear_error: 0.0001,
            fluid_min_pressure_iterations: 2,
            fluid_max_pressure_iterations: 70,
            fluid_max_density_error: 0.01,
            fluid_min_divergence_iterations: 3,
            fluid_max_divergence_iterations: 60,
            fluid_max_divergence_error: 0.02,
            ..Scene::default()
        };
        scene.bodies.push(Body::new(
            7,
            Shape::Circle { radius: 1.0 },
            Vec2::new(2.0, 3.0),
        ));
        scene.bodies[0].attraction = true;
        scene.bodies[0].collision_layer = 4;
        scene.bodies[0].collision_mask = 0b0101_1010;
        let cutter = Body::new(12, Shape::Circle { radius: 0.5 }, Vec2::new(2.0, 3.0));
        let carved = crate::model::carve_shape(&scene.bodies[0], &cutter).unwrap();
        scene
            .bodies
            .push(Body::new(13, carved, Vec2::new(2.0, 3.0)));
        scene.joints.push(Joint {
            id: 8,
            body_a: None,
            body_b: Some(7),
            anchor_a: Vec2::new(0.0, 5.0),
            anchor_b: Vec2::ZERO,
            kind: JointKind::Spring {
                rest_length: 3.0,
                stiffness: 12.0,
                damping: 0.8,
            },
            color: [220, 80, 140, 255],
            glue_marker_size: None,
            axle_marker_size: None,
        });
        scene.joints.push(Joint {
            id: 10,
            body_a: None,
            body_b: Some(7),
            anchor_a: Vec2::new(2.0, 3.0),
            anchor_b: Vec2::ZERO,
            kind: JointKind::Fixed,
            color: [200, 170, 255, 255],
            glue_marker_size: Some(0.375),
            axle_marker_size: None,
        });
        scene.joints.push(Joint {
            id: 11,
            body_a: None,
            body_b: Some(7),
            anchor_a: Vec2::new(2.0, 3.0),
            anchor_b: Vec2::ZERO,
            kind: JointKind::Revolute {
                motor_enabled: false,
                motor_speed: 2.0,
                motor_torque: 10.0,
            },
            color: [0, 145, 155, 255],
            glue_marker_size: None,
            axle_marker_size: Some(0.25),
        });
        scene.tracers.push(Tracer {
            id: 9,
            body: 7,
            local_anchor: Vec2::new(0.5, -0.25),
            color: [80, 220, 140, 200],
            stroke_width: 3.5,
            duration: 15.0,
        });
        let path = std::env::temp_dir().join(format!(
            "physics-sandbox-test-{}-{}.json",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        save(&scene, &path).unwrap();
        assert_eq!(load(&path).unwrap(), scene);
        fs::remove_file(path).unwrap();
    }

    #[test]
    fn preferences_round_trip() {
        let path = std::env::temp_dir().join(format!(
            "physics-sandbox-preferences-test-{}-{}.json",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let preferences = Preferences {
            font_size: 20.0,
            inspector_width: 420.0,
            window_size: [1440.0, 900.0],
            maximized: true,
            button_color: [32, 48, 72, 255],
            show_grid: false,
            snap: true,
            solver_iterations: 12,
            substeps: 4,
            length_unit: 100.0,
            num_internal_pgs_iterations: 8,
            num_internal_stabilization_iterations: 3,
            max_ccd_substeps: 5,
            normalized_prediction_distance: 0.04,
            normalized_allowed_linear_error: 0.01,
            fluid_particle_radius: 0.12,
            fluid_boundary_force_coefficient: 0.25,
            fluid_min_pressure_iterations: 2,
            fluid_max_pressure_iterations: 70,
            fluid_max_density_error: 0.01,
            fluid_min_divergence_iterations: 3,
            fluid_max_divergence_iterations: 60,
            fluid_max_divergence_error: 0.02,
            liquid_threads: 6,
        };
        save_preferences_to(&path, &preferences).unwrap();
        assert_eq!(load_preferences_from(&path), Some(preferences));
        fs::write(&path, r#"{"font_size":18.0,"button_hue":150.0}"#).unwrap();
        assert_eq!(
            load_preferences_from(&path),
            Some(Preferences {
                font_size: 18.0,
                inspector_width: 372.92578,
                window_size: [1280.0, 800.0],
                maximized: true,
                button_color: [73, 73, 73, 255],
                show_grid: true,
                snap: false,
                solver_iterations: 8,
                substeps: 8,
                length_unit: 1.0,
                num_internal_pgs_iterations: 1,
                num_internal_stabilization_iterations: 1,
                max_ccd_substeps: 1,
                normalized_prediction_distance: 0.0,
                normalized_allowed_linear_error: 0.0001,
                fluid_particle_radius: 0.08,
                fluid_boundary_force_coefficient: 1.0,
                fluid_min_pressure_iterations: 1,
                fluid_max_pressure_iterations: 50,
                fluid_max_density_error: 0.05,
                fluid_min_divergence_iterations: 1,
                fluid_max_divergence_iterations: 50,
                fluid_max_divergence_error: 0.1,
                liquid_threads: 4,
            })
        );
        for invalid in [
            Preferences {
                fluid_min_pressure_iterations: 0,
                ..Preferences::default()
            },
            Preferences {
                fluid_min_pressure_iterations: 20,
                fluid_max_pressure_iterations: 10,
                ..Preferences::default()
            },
            Preferences {
                fluid_max_density_error: 0.51,
                ..Preferences::default()
            },
            Preferences {
                fluid_min_divergence_iterations: 20,
                fluid_max_divergence_iterations: 10,
                ..Preferences::default()
            },
            Preferences {
                fluid_max_divergence_error: 2.01,
                ..Preferences::default()
            },
        ] {
            save_preferences_to(&path, &invalid).unwrap();
            assert_eq!(load_preferences_from(&path), None);
        }
        fs::remove_file(path).unwrap();
    }
}
