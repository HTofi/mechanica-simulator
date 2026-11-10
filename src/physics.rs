use crate::model::{Body, BodyType, JointKind, ObjectId, Scene, Shape, Vec2};
use rapier2d::prelude::*;
use std::collections::{HashMap, HashSet};

pub const FIXED_DT: f32 = 1.0 / 120.0;
const MAX_STEPS_PER_FRAME: usize = 16;

#[derive(Clone, Copy, Debug)]
pub struct MouseDrag {
    pub body: ObjectId,
    pub local_anchor: Vec2,
    pub target: Vec2,
}

#[derive(Default)]
pub struct SimulationClock {
    accumulator: f32,
    pub simulation_time: f64,
    pub dropped_frames: u64,
}

impl SimulationClock {
    pub fn advance(&mut self, frame_time: f32, speed: f32, mut step: impl FnMut()) -> usize {
        self.accumulator += frame_time.clamp(0.0, 0.1) * speed;
        let mut steps = 0;
        while self.accumulator >= FIXED_DT && steps < MAX_STEPS_PER_FRAME {
            step();
            self.accumulator -= FIXED_DT;
            self.simulation_time += f64::from(FIXED_DT);
            steps += 1;
        }
        if self.accumulator >= FIXED_DT {
            self.accumulator %= FIXED_DT;
            self.dropped_frames += 1;
        }
        steps
    }

    pub fn stepped(&mut self) {
        self.simulation_time += f64::from(FIXED_DT);
    }

    pub fn interpolation(&self) -> f32 {
        (self.accumulator / FIXED_DT).clamp(0.0, 1.0)
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

#[derive(Clone, Copy)]
struct Pose {
    position: Vec2,
    rotation: f32,
}

pub struct Physics {
    pub world: PhysicsWorld,
    handles: HashMap<ObjectId, RigidBodyHandle>,
    background: RigidBodyHandle,
    previous: HashMap<ObjectId, Pose>,
    current: HashMap<ObjectId, Pose>,
}

impl Physics {
    fn configure_world(world: &mut PhysicsWorld, scene: &Scene) {
        let parameters = &mut world.integration_parameters;
        parameters.dt = FIXED_DT;
        let smallest_length = scene
            .bodies
            .iter()
            .map(|body| body.shape.area().sqrt())
            .fold(f32::INFINITY, f32::min);
        if smallest_length < 0.1 {
            let length_unit = smallest_length.max(0.001);
            parameters.length_unit = length_unit;
            parameters.normalized_max_linear_velocity = 400.0 / length_unit;
            parameters.normalized_max_corrective_velocity = 3.0 / length_unit;
            parameters.normalized_allowed_linear_error = 0.0001;
        }
    }

    pub fn new(scene: &Scene) -> Self {
        let mut world = PhysicsWorld::new();
        Self::configure_world(&mut world, scene);
        let background = world.insert_body(RigidBodyBuilder::fixed());
        let mut physics = Self {
            world,
            handles: HashMap::new(),
            background,
            previous: HashMap::new(),
            current: HashMap::new(),
        };
        physics.rebuild(scene);
        physics
    }

    pub fn rebuild(&mut self, scene: &Scene) {
        self.world = PhysicsWorld::new();
        self.world.gravity = vector(scene.gravity);
        Self::configure_world(&mut self.world, scene);
        self.background = self.world.insert_body(RigidBodyBuilder::fixed());
        self.handles.clear();
        self.previous.clear();
        self.current.clear();

        for body in &scene.bodies {
            let builder = match body.body_type {
                BodyType::Dynamic => RigidBodyBuilder::dynamic(),
                BodyType::Static => RigidBodyBuilder::fixed(),
            };
            let rigid_body = builder
                .translation(vector(body.position))
                .rotation(body.rotation)
                .linvel(vector(body.linear_velocity))
                .angvel(body.angular_velocity)
                .dominance_group(if body.shape.area().sqrt() < 0.1 { 1 } else { 0 })
                .ccd_enabled(body.ccd)
                .build();
            let Some(collider) = collider(body) else {
                continue;
            };
            let (handle, _) = self.world.insert(rigid_body, collider);
            self.handles.insert(body.id, handle);
            let pose = Pose {
                position: body.position,
                rotation: body.rotation,
            };
            self.previous.insert(body.id, pose);
            self.current.insert(body.id, pose);
        }

        for joint in &scene.joints {
            let JointKind::Revolute {
                motor_enabled,
                motor_speed,
                motor_torque,
            } = joint.kind
            else {
                continue;
            };
            let handle_a = self.handle_or_background(joint.body_a);
            let handle_b = self.handle_or_background(joint.body_b);
            let (Some(handle_a), Some(handle_b)) = (handle_a, handle_b) else {
                continue;
            };
            let mut builder = RevoluteJointBuilder::new()
                .local_anchor1(vector(joint.anchor_a))
                .local_anchor2(vector(joint.anchor_b))
                .contacts_enabled(false);
            if motor_enabled {
                builder = builder
                    .motor_model(MotorModel::ForceBased)
                    .motor_velocity(motor_speed, 100.0)
                    .motor_max_force(motor_torque);
            }
            self.world.insert_impulse_joint(handle_a, handle_b, builder);
        }
    }

    pub fn step(&mut self, scene: &mut Scene, mouse_drag: Option<MouseDrag>) -> usize {
        self.previous.clone_from(&self.current);
        self.world.gravity = vector(scene.gravity);
        self.apply_forces(scene, mouse_drag);
        self.world.step();
        for (id, handle) in &self.handles {
            if let Some(body) = self.world.bodies.get(*handle) {
                self.current.insert(
                    *id,
                    Pose {
                        position: vec2(body.translation()),
                        rotation: body.rotation().angle(),
                    },
                );
            }
        }
        self.cull_outside_kill_radius(scene)
    }

    fn cull_outside_kill_radius(&mut self, scene: &mut Scene) -> usize {
        let Some(radius) = scene.kill_radius else {
            return 0;
        };
        let radius_squared = radius * radius;
        let removed: HashSet<_> = self
            .current
            .iter()
            .filter_map(|(id, pose)| {
                (!pose.position.is_finite() || pose.position.length_squared() > radius_squared)
                    .then_some(*id)
            })
            .collect();
        for id in &removed {
            if let Some(handle) = self.handles.remove(id) {
                self.world.remove_body(handle);
            }
            self.previous.remove(id);
            self.current.remove(id);
        }
        if !removed.is_empty() {
            scene.bodies.retain(|body| !removed.contains(&body.id));
            scene.joints.retain(|joint| {
                !joint.body_a.is_some_and(|id| removed.contains(&id))
                    && !joint.body_b.is_some_and(|id| removed.contains(&id))
            });
        }
        removed.len()
    }

    pub fn sync_scene(&self, scene: &mut Scene, interpolation: f32) {
        for body in &mut scene.bodies {
            let (Some(current), Some(previous)) =
                (self.current.get(&body.id), self.previous.get(&body.id))
            else {
                continue;
            };
            body.position = lerp_vec(previous.position, current.position, interpolation);
            body.rotation = previous.rotation
                + shortest_angle(previous.rotation, current.rotation) * interpolation;
            if let Some(rigid_body) = self.rigid_body(body.id) {
                body.linear_velocity = vec2(rigid_body.linvel());
                body.angular_velocity = rigid_body.angvel();
            }
        }
    }

    pub fn rigid_body(&self, id: ObjectId) -> Option<&RigidBody> {
        self.world.bodies.get(*self.handles.get(&id)?)
    }

    fn handle_or_background(&self, id: Option<ObjectId>) -> Option<RigidBodyHandle> {
        match id {
            Some(id) => self.handles.get(&id).copied(),
            None => Some(self.background),
        }
    }

    fn apply_forces(&mut self, scene: &Scene, mouse_drag: Option<MouseDrag>) {
        for (_, body) in self.world.bodies.iter_mut() {
            body.reset_forces(false);
            body.reset_torques(false);
        }
        let mut applications = Vec::new();
        for joint in &scene.joints {
            if !matches!(joint.kind, JointKind::Spring { .. }) {
                continue;
            }
            let (Some(handle_a), Some(handle_b)) = (
                self.handle_or_background(joint.body_a),
                self.handle_or_background(joint.body_b),
            ) else {
                continue;
            };
            if let Some((point_a, point_b, force_a)) =
                spring_force(&self.world.bodies, handle_a, handle_b, joint)
            {
                applications.push((handle_a, point_a, force_a));
                applications.push((handle_b, point_b, -force_a));
            }
        }
        if let Some(drag) = mouse_drag
            && let Some(handle) = self.handles.get(&drag.body).copied()
            && let Some(body) = self.world.bodies.get(handle)
        {
            let at_point = body.position().transform_point(vector(drag.local_anchor));
            let center = body.translation();
            let offset = at_point - center;
            let target = vector(drag.target);
            let point_velocity =
                body.linvel() + vector(Vec2::new(-offset.y, offset.x)) * body.angvel();
            let inverse_effective_mass = body.mass().recip()
                + offset.length_squared()
                    * body.mass_properties().effective_angular_inertia().recip();
            let effective_mass = inverse_effective_mass.recip();
            let frequency = 15.0;
            let stiffness = effective_mass * frequency.powi(2);
            let damping = 2.0 * effective_mass * frequency;
            let force = (target - at_point) * stiffness - point_velocity * damping;
            applications.push((handle, at_point, force));
        }
        for (handle, at_point, force) in applications {
            if let Some(body) = self.world.bodies.get_mut(handle)
                && body.is_dynamic()
            {
                body.add_force_at_point(force, at_point, true);
            }
        }
    }
}

fn spring_force(
    bodies: &RigidBodySet,
    handle_a: RigidBodyHandle,
    handle_b: RigidBodyHandle,
    joint: &crate::model::Joint,
) -> Option<(Vector, Vector, Vector)> {
    let JointKind::Spring {
        rest_length,
        stiffness,
        damping,
    } = joint.kind
    else {
        return None;
    };
    let body_a = bodies.get(handle_a)?;
    let body_b = bodies.get(handle_b)?;
    let point_a = body_a.position().transform_point(vector(joint.anchor_a));
    let point_b = body_b.position().transform_point(vector(joint.anchor_b));
    let delta = point_b - point_a;
    let distance = delta.length();
    if distance < 0.00001 {
        return None;
    }
    let direction = delta / distance;
    let offset_a = point_a - body_a.translation();
    let offset_b = point_b - body_b.translation();
    let velocity_a = body_a.linvel() + vector(Vec2::new(-offset_a.y, offset_a.x)) * body_a.angvel();
    let velocity_b = body_b.linvel() + vector(Vec2::new(-offset_b.y, offset_b.x)) * body_b.angvel();
    let relative_speed = (velocity_b - velocity_a).dot(direction);
    let magnitude = stiffness * (distance - rest_length) + damping * relative_speed;
    Some((point_a, point_b, direction * magnitude))
}

fn collider(body: &Body) -> Option<Collider> {
    let builder = match &body.shape {
        Shape::Circle { radius } => ColliderBuilder::ball(*radius),
        Shape::Box { half_extents } => ColliderBuilder::cuboid(half_extents.x, half_extents.y),
        Shape::Polygon { vertices } => {
            let points: Vec<_> = vertices.iter().copied().map(vector).collect();
            ColliderBuilder::convex_hull(&points)?
        }
    };
    Some(
        builder
            .density(body.density)
            .friction(body.friction)
            .restitution(body.restitution)
            .build(),
    )
}

fn vector(value: Vec2) -> Vector {
    Vector::new(value.x, value.y)
}

fn vec2(value: Vector) -> Vec2 {
    Vec2::new(value.x, value.y)
}

fn lerp_vec(a: Vec2, b: Vec2, amount: f32) -> Vec2 {
    a + (b - a) * amount
}

fn shortest_angle(a: f32, b: f32) -> f32 {
    (b - a + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn falling_body_moves_under_gravity() {
        let mut scene = Scene::default();
        scene.bodies.push(Body::new(
            1,
            Shape::Circle { radius: 0.5 },
            Vec2::new(0.0, 5.0),
        ));
        let mut physics = Physics::new(&scene);
        let start = physics.rigid_body(1).unwrap().translation().y;
        for _ in 0..120 {
            physics.step(&mut scene, None);
        }
        assert!(physics.rigid_body(1).unwrap().translation().y < start - 4.0);
    }

    #[test]
    fn body_rests_on_ground() {
        let mut scene = Scene::default();
        let mut ground = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(5.0, 0.2),
            },
            Vec2::new(0.0, -0.2),
        );
        ground.body_type = BodyType::Static;
        scene.bodies.push(ground);
        scene.bodies.push(Body::new(
            2,
            Shape::Circle { radius: 0.5 },
            Vec2::new(0.0, 1.0),
        ));
        let mut physics = Physics::new(&scene);
        for _ in 0..240 {
            physics.step(&mut scene, None);
        }
        let height = physics.rigid_body(2).unwrap().translation().y;
        assert!((height - 0.5).abs() < 0.03, "height was {height}");
    }

    #[test]
    fn loaded_centimeter_box_does_not_sink_into_ground() {
        let mut scene = Scene::default();
        let mut ground = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(1.0, 0.1),
            },
            Vec2::new(0.0, -0.1),
        );
        ground.body_type = BodyType::Static;
        scene.bodies.push(ground);
        let mut small = Body::new(
            2,
            Shape::Box {
                half_extents: Vec2::new(0.005, 0.005),
            },
            Vec2::new(0.0, 0.005),
        );
        small.density = 100.0;
        scene.bodies.push(small);
        let mut large = Body::new(
            3,
            Shape::Box {
                half_extents: Vec2::new(0.5, 0.2),
            },
            Vec2::new(0.0, 0.21),
        );
        large.density = 100.0;
        scene.bodies.push(large);
        let mut physics = Physics::new(&scene);
        for _ in 0..600 {
            physics.step(&mut scene, None);
        }
        let height = physics.rigid_body(2).unwrap().translation().y;
        assert!(height > 0.003, "small box sank to center height {height}");
        let large = physics.rigid_body(3).unwrap();
        assert!(large.translation().x.abs() < 0.05);
        assert!(large.rotation().angle().abs() < 0.1);
        let large_bottom = large.translation().y - 0.2;
        let small_top = height + 0.005;
        assert!(
            large_bottom >= small_top - 0.001,
            "large box bottom {large_bottom} overlaps small box top {small_top}"
        );
    }

    #[test]
    fn dropping_large_box_onto_small_box_does_not_add_energy() {
        let mut scene = Scene::default();
        let mut ground = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(1.0, 0.1),
            },
            Vec2::new(0.0, -0.1),
        );
        ground.body_type = BodyType::Static;
        scene.bodies.push(ground);
        let mut small = Body::new(
            2,
            Shape::Box {
                half_extents: Vec2::new(0.005, 0.005),
            },
            Vec2::new(0.0, 0.005),
        );
        small.density = 100.0;
        scene.bodies.push(small);
        let mut large = Body::new(
            3,
            Shape::Box {
                half_extents: Vec2::new(0.5, 0.2),
            },
            Vec2::new(0.0, 1.0),
        );
        large.density = 100.0;
        scene.bodies.push(large);
        let mut physics = Physics::new(&scene);
        let mut max_upward_speed = 0.0_f32;
        let mut late_speed = 0.0_f32;
        for step in 0..600 {
            physics.step(&mut scene, None);
            let velocity = physics.rigid_body(3).unwrap().linvel();
            max_upward_speed = max_upward_speed.max(velocity.y);
            if step >= 240 {
                late_speed = late_speed.max(velocity.length());
            }
        }
        assert!(physics.rigid_body(3).unwrap().translation().x.abs() < 0.1);
        assert!(
            max_upward_speed < 1.0,
            "large box rebounded at {max_upward_speed} m/s"
        );
        assert!(
            late_speed < 0.2,
            "large box was still moving at {late_speed} m/s long after impact"
        );
    }

    #[test]
    fn revolute_motor_drives_suspended_body() {
        let mut scene = crate::examples::pendulum();
        let JointKind::Revolute { motor_enabled, .. } = &mut scene.joints[0].kind else {
            unreachable!()
        };
        *motor_enabled = true;
        let mut physics = Physics::new(&scene);
        for _ in 0..120 {
            physics.step(&mut scene, None);
        }
        let speed = physics.rigid_body(1).unwrap().angvel();
        assert!(speed > 1.5, "motor speed was {speed}");
    }

    #[test]
    fn kill_radius_removes_body_and_attached_joints() {
        let mut scene = crate::examples::pendulum();
        scene.kill_radius = Some(1.0);
        let mut physics = Physics::new(&scene);
        assert_eq!(physics.step(&mut scene, None), 1);
        assert!(scene.bodies.is_empty());
        assert!(scene.joints.is_empty());
        assert!(physics.rigid_body(1).is_none());
    }

    #[test]
    fn disabled_kill_radius_retains_distant_body() {
        let mut scene = Scene {
            kill_radius: None,
            ..Scene::default()
        };
        scene.bodies.push(Body::new(
            1,
            Shape::Circle { radius: 0.5 },
            Vec2::new(1000.0, 0.0),
        ));
        let mut physics = Physics::new(&scene);
        assert_eq!(physics.step(&mut scene, None), 0);
        assert_eq!(scene.bodies.len(), 1);
        assert!(physics.rigid_body(1).is_some());
    }

    #[test]
    fn mouse_force_moves_grabbed_body() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        scene
            .bodies
            .push(Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO));
        let mut physics = Physics::new(&scene);
        for _ in 0..120 {
            physics.step(
                &mut scene,
                Some(MouseDrag {
                    body: 1,
                    local_anchor: Vec2::ZERO,
                    target: Vec2::new(2.0, 0.0),
                }),
            );
        }
        assert!(physics.rigid_body(1).unwrap().translation().x > 1.0);
    }

    #[test]
    fn released_mouse_drag_removes_force_and_torque() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        scene
            .bodies
            .push(Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO));
        let mut physics = Physics::new(&scene);
        physics.step(
            &mut scene,
            Some(MouseDrag {
                body: 1,
                local_anchor: Vec2::new(0.0, 0.5),
                target: Vec2::new(1.0, 0.5),
            }),
        );
        let after_drag = physics.rigid_body(1).unwrap().angvel();
        assert!(after_drag.abs() > 0.1);
        physics.step(&mut scene, None);
        let after_release = physics.rigid_body(1).unwrap().angvel();
        assert!(
            (after_release - after_drag).abs() < 0.0001,
            "angular velocity changed from {after_drag} to {after_release} after release"
        );
    }

    #[test]
    fn stress_ball_mouse_drag_remains_stable() {
        let mut scene = crate::examples::stress();
        let mut physics = Physics::new(&scene);
        for _ in 0..120 {
            physics.step(&mut scene, None);
        }
        let local_anchor = Vec2::new(0.18, 0.0);
        let target = {
            let body = physics.rigid_body(491).unwrap();
            vec2(body.position().transform_point(vector(local_anchor))) + Vec2::new(0.0, 1.0)
        };
        let mut max_speed = 0.0_f32;
        let mut max_angular_speed = 0.0_f32;
        for _ in 0..240 {
            physics.step(
                &mut scene,
                Some(MouseDrag {
                    body: 491,
                    local_anchor,
                    target,
                }),
            );
            let body = physics.rigid_body(491).unwrap();
            max_speed = max_speed.max(body.linvel().length());
            max_angular_speed = max_angular_speed.max(body.angvel().abs());
        }
        assert!(max_speed < 20.0, "maximum speed was {max_speed}");
        assert!(
            max_angular_speed < 30.0,
            "maximum angular speed was {max_angular_speed}"
        );
    }

    #[test]
    fn clock_limits_catch_up() {
        let mut clock = SimulationClock::default();
        let mut steps = 0;
        clock.advance(0.1, 4.0, || steps += 1);
        assert_eq!(steps, MAX_STEPS_PER_FRAME);
        assert_eq!(clock.dropped_frames, 1);
    }
}
