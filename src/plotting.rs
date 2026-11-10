use crate::model::{ObjectId, Vec2};
use crate::physics::{FIXED_DT, Physics};
use std::collections::{HashMap, VecDeque};
use std::fmt::Write;
use std::fs;
use std::path::Path;

pub const DEFAULT_SAMPLE_RATE: f32 = 25.0;
pub const MEMORY_WARNING_THRESHOLD: usize = 50_000;
const DEFAULT_HISTORY_SECONDS: f64 = 60.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    Position,
    Velocity,
    Acceleration,
    Rotation,
    AngularVelocity,
    AngularAcceleration,
    KineticEnergy,
}

impl Quantity {
    pub const ALL: [Self; 7] = [
        Self::Position,
        Self::Velocity,
        Self::Acceleration,
        Self::Rotation,
        Self::AngularVelocity,
        Self::AngularAcceleration,
        Self::KineticEnergy,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Position => "Position",
            Self::Velocity => "Velocity",
            Self::Acceleration => "Acceleration",
            Self::Rotation => "Rotation",
            Self::AngularVelocity => "Angular velocity",
            Self::AngularAcceleration => "Angular acceleration",
            Self::KineticEnergy => "Kinetic energy",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Self::Position => "m",
            Self::Velocity => "m/s",
            Self::Acceleration => "m/s²",
            Self::Rotation => "rad",
            Self::AngularVelocity => "rad/s",
            Self::AngularAcceleration => "rad/s²",
            Self::KineticEnergy => "J",
        }
    }

    pub fn is_vector(self) -> bool {
        matches!(self, Self::Position | Self::Velocity | Self::Acceleration)
    }

    pub fn has_magnitude(self) -> bool {
        matches!(self, Self::Velocity | Self::Acceleration)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ObjectSample {
    pub time: f64,
    pub position: Vec2,
    pub velocity: Vec2,
    pub acceleration: Option<Vec2>,
    pub rotation: f32,
    pub angular_velocity: f32,
    pub angular_acceleration: Option<f32>,
    pub translational_energy: f32,
    pub rotational_energy: f32,
}

pub struct BodyState {
    pub position: Vec2,
    pub velocity: Vec2,
    pub rotation: f32,
    pub angular_velocity: f32,
    pub mass: f32,
    pub angular_inertia: f32,
}

pub struct PlotSession {
    pub samples: VecDeque<ObjectSample>,
    pub sample_rate: f32,
    pub history_seconds: f64,
    pub quantity: Quantity,
    pub show_primary: bool,
    pub show_secondary: bool,
    pub show_magnitude: bool,
    next_sample_time: f64,
    previous_velocity: Option<Vec2>,
    previous_angular_velocity: Option<f32>,
    latest_acceleration: Option<Vec2>,
    latest_angular_acceleration: Option<f32>,
    rotation_state: Option<(f32, f32)>,
}

impl PlotSession {
    pub fn new(time: f64) -> Self {
        Self {
            samples: VecDeque::new(),
            sample_rate: DEFAULT_SAMPLE_RATE,
            history_seconds: DEFAULT_HISTORY_SECONDS,
            quantity: Quantity::Velocity,
            show_primary: true,
            show_secondary: true,
            show_magnitude: false,
            next_sample_time: time,
            previous_velocity: None,
            previous_angular_velocity: None,
            latest_acceleration: None,
            latest_angular_acceleration: None,
            rotation_state: None,
        }
    }

    pub fn set_sample_rate(&mut self, rate: f32, time: f64) {
        self.sample_rate = rate.clamp(1.0, 120.0);
        self.next_sample_time = if self.samples.is_empty() {
            time
        } else {
            time + f64::from(1.0 / self.sample_rate)
        };
    }

    pub fn set_history_seconds(&mut self, seconds: f64, time: f64) {
        self.history_seconds = seconds.clamp(1.0, 86400.0);
        while self
            .samples
            .front()
            .is_some_and(|sample| sample.time < time - self.history_seconds)
        {
            self.samples.pop_front();
        }
    }

    pub fn clear(&mut self, time: f64) {
        self.samples.clear();
        self.next_sample_time = time;
        self.previous_velocity = None;
        self.previous_angular_velocity = None;
        self.latest_acceleration = None;
        self.latest_angular_acceleration = None;
        self.rotation_state = None;
    }

    pub fn record(&mut self, time: f64, state: BodyState) {
        let BodyState {
            position,
            velocity,
            rotation,
            angular_velocity,
            mass,
            angular_inertia,
        } = state;
        if let Some(previous) = self.previous_velocity {
            self.latest_acceleration = Some((velocity - previous) / FIXED_DT);
        }
        if let Some(previous) = self.previous_angular_velocity {
            self.latest_angular_acceleration = Some((angular_velocity - previous) / FIXED_DT);
        }
        self.previous_velocity = Some(velocity);
        self.previous_angular_velocity = Some(angular_velocity);

        let unwrapped_rotation = if let Some((raw, unwrapped)) = self.rotation_state {
            let delta = (rotation - raw + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU)
                - std::f32::consts::PI;
            unwrapped + delta
        } else {
            rotation
        };
        self.rotation_state = Some((rotation, unwrapped_rotation));

        if time + 0.000000001 >= self.next_sample_time {
            self.samples.push_back(ObjectSample {
                time,
                position,
                velocity,
                acceleration: self.latest_acceleration,
                rotation: unwrapped_rotation,
                angular_velocity,
                angular_acceleration: self.latest_angular_acceleration,
                translational_energy: 0.5 * mass * velocity.length_squared(),
                rotational_energy: 0.5 * angular_inertia * angular_velocity.powi(2),
            });
            let interval = f64::from(1.0 / self.sample_rate);
            while self.next_sample_time <= time {
                self.next_sample_time += interval;
            }
        }
        while self
            .samples
            .front()
            .is_some_and(|sample| sample.time < time - self.history_seconds)
        {
            self.samples.pop_front();
        }
    }
}

pub fn record_plots(plots: &mut HashMap<ObjectId, PlotSession>, physics: &Physics, time: f64) {
    for (id, session) in plots {
        let Some(body) = physics.rigid_body(*id) else {
            continue;
        };
        session.record(
            time,
            BodyState {
                position: Vec2::new(body.translation().x, body.translation().y),
                velocity: Vec2::new(body.linvel().x, body.linvel().y),
                rotation: body.rotation().angle(),
                angular_velocity: body.angvel(),
                mass: body.mass(),
                angular_inertia: body.mass_properties().effective_angular_inertia(),
            },
        );
    }
}

pub fn save_csv(path: &Path, session: &PlotSession) -> Result<(), String> {
    fs::write(path, csv_text(session))
        .map_err(|error| format!("Could not save {}: {error}", path.display()))
}

fn csv_text(session: &PlotSession) -> String {
    let mut output = String::from(
        "time_s,position_x_m,position_y_m,velocity_x_m_per_s,velocity_y_m_per_s,acceleration_x_m_per_s2,acceleration_y_m_per_s2,rotation_rad,angular_velocity_rad_per_s,angular_acceleration_rad_per_s2,translational_kinetic_energy_j,rotational_kinetic_energy_j\n",
    );
    for sample in &session.samples {
        let acceleration = sample
            .acceleration
            .map(|value| format!("{},{}", value.x, value.y))
            .unwrap_or_else(|| ",".into());
        let angular_acceleration = sample
            .angular_acceleration
            .map(|value| value.to_string())
            .unwrap_or_default();
        writeln!(
            output,
            "{},{},{},{},{},{},{},{},{},{},{}",
            sample.time,
            sample.position.x,
            sample.position.y,
            sample.velocity.x,
            sample.velocity.y,
            acceleration,
            sample.rotation,
            sample.angular_velocity,
            angular_acceleration,
            sample.translational_energy,
            sample.rotational_energy
        )
        .expect("writing CSV to a String cannot fail");
    }
    output
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Body, BodyType, Scene, Shape};
    use std::time::{SystemTime, UNIX_EPOCH};

    fn state(position: Vec2, velocity: Vec2, rotation: f32, angular_velocity: f32) -> BodyState {
        BodyState {
            position,
            velocity,
            rotation,
            angular_velocity,
            mass: 1.0,
            angular_inertia: 1.0,
        }
    }

    #[test]
    fn scheduled_sampling_and_fixed_step_derivatives() {
        let mut session = PlotSession::new(0.0);
        session.set_sample_rate(10.0, 0.0);
        session.record(0.0, state(Vec2::ZERO, Vec2::ZERO, 0.0, 0.0));
        for step in 1..=120 {
            session.record(
                f64::from(step) * f64::from(FIXED_DT),
                state(Vec2::ZERO, Vec2::new(step as f32, 0.0), 0.0, step as f32),
            );
        }
        assert_eq!(session.samples.len(), 11);
        assert!(session.samples[0].acceleration.is_none());
        let acceleration = session.samples[1].acceleration.unwrap();
        assert!((acceleration.x - 120.0).abs() < 0.001);
        assert_eq!(acceleration.y, 0.0);
        assert!((session.samples[1].angular_acceleration.unwrap() - 120.0).abs() < 0.001);
        assert!((session.samples[1].time - 0.1).abs() < 0.000001);
    }

    #[test]
    fn maximum_sampling_rate_and_rotation_unwrap() {
        let mut session = PlotSession::new(0.0);
        session.set_sample_rate(120.0, 0.0);
        session.record(
            0.0,
            state(Vec2::ZERO, Vec2::ZERO, std::f32::consts::PI - 0.1, 0.0),
        );
        session.record(
            f64::from(FIXED_DT),
            state(Vec2::ZERO, Vec2::ZERO, -std::f32::consts::PI + 0.1, 0.0),
        );
        assert_eq!(session.samples.len(), 2);
        assert!((session.samples[1].rotation - (std::f32::consts::PI + 0.1)).abs() < 0.00001);
    }

    #[test]
    fn history_duration_is_configurable() {
        let mut session = PlotSession::new(0.0);
        session.set_sample_rate(120.0, 0.0);
        for step in 0..=7500 {
            session.record(
                step as f64 * f64::from(FIXED_DT),
                state(Vec2::ZERO, Vec2::ZERO, 0.0, 0.0),
            );
        }
        let duration = session.samples.back().unwrap().time - session.samples.front().unwrap().time;
        assert!(duration <= DEFAULT_HISTORY_SECONDS + f64::from(FIXED_DT));

        let time = session.samples.back().unwrap().time;
        session.set_history_seconds(120.0, time);
        for step in 7501..=15000 {
            session.record(
                step as f64 * f64::from(FIXED_DT),
                state(Vec2::ZERO, Vec2::ZERO, 0.0, 0.0),
            );
        }
        let duration = session.samples.back().unwrap().time - session.samples.front().unwrap().time;
        assert!(duration > DEFAULT_HISTORY_SECONDS);
        assert!(duration <= 120.0 + f64::from(FIXED_DT));
    }

    #[test]
    fn kinetic_energy_uses_rapier_mass_properties() {
        for shape in [
            Shape::Circle { radius: 0.5 },
            Shape::Polygon {
                vertices: vec![
                    Vec2::new(0.0, 0.0),
                    Vec2::new(2.0, 0.0),
                    Vec2::new(2.0, 1.0),
                    Vec2::new(1.0, 1.0),
                    Vec2::new(1.0, 2.0),
                    Vec2::new(0.0, 2.0),
                ],
            },
        ] {
            let mut scene = Scene::default();
            let mut body = Body::new(1, shape, Vec2::ZERO);
            body.body_type = BodyType::Dynamic;
            body.linear_velocity = Vec2::new(2.0, 0.0);
            body.angular_velocity = 3.0;
            scene.bodies.push(body);
            let physics = Physics::new(&scene);
            let rigid_body = physics.rigid_body(1).unwrap();
            let inertia = rigid_body.mass_properties().effective_angular_inertia();
            let mut session = PlotSession::new(0.0);
            session.record(
                0.0,
                BodyState {
                    position: Vec2::ZERO,
                    velocity: Vec2::new(2.0, 0.0),
                    rotation: 0.0,
                    angular_velocity: 3.0,
                    mass: rigid_body.mass(),
                    angular_inertia: inertia,
                },
            );
            let sample = session.samples[0];
            assert_eq!(sample.translational_energy, 2.0 * rigid_body.mass());
            assert!((sample.rotational_energy - 4.5 * inertia).abs() < 0.0001);
            assert!(sample.rotational_energy > 0.0);
        }
    }

    #[test]
    fn real_physics_sampling_has_no_paused_duplicates() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        let mut body = Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        body.linear_velocity = Vec2::new(1.0, 0.0);
        scene.bodies.push(body);
        let mut physics = Physics::new(&scene);
        let mut plots = HashMap::new();
        let mut session = PlotSession::new(0.0);
        session.set_sample_rate(120.0, 0.0);
        plots.insert(1, session);
        record_plots(&mut plots, &physics, 0.0);
        physics.step(&mut scene, None);
        let time = f64::from(FIXED_DT);
        record_plots(&mut plots, &physics, time);
        let session = plots.get(&1).unwrap();
        assert_eq!(session.samples.len(), 2);
        assert!(session.samples[1].position.x > 0.0);
        record_plots(&mut plots, &physics, time);
        assert_eq!(plots.get(&1).unwrap().samples.len(), 2);
    }

    #[test]
    fn csv_contains_units_and_all_samples() {
        let mut session = PlotSession::new(0.0);
        session.record(0.0, state(Vec2::new(1.0, 2.0), Vec2::ZERO, 0.0, 0.0));
        let path = std::env::temp_dir().join(format!(
            "physics-sandbox-plot-test-{}-{}.csv",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        save_csv(&path, &session).unwrap();
        let contents = fs::read_to_string(&path).unwrap();
        fs::remove_file(path).unwrap();
        assert!(contents.starts_with("time_s,position_x_m,position_y_m"));
        assert!(contents.contains("angular_acceleration_rad_per_s2"));
        assert!(contents.contains("0,1,2,0,0,,"));
        assert_eq!(contents.lines().count(), 2);
    }
}
