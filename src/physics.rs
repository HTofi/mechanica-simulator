use crate::model::{Body, BodyType, FluidParticle, JointKind, ObjectId, Scene, Shape, Vec2};
use rapier2d::parry::query::{NonlinearRigidMotion, cast_shapes_nonlinear};
use rapier2d::parry::shape::Ball;
use rapier2d::prelude::*;
use salva2d::integrations::rapier::{ColliderSampling, FluidsPipeline};
use salva2d::math::Vector as SalvaVector;
use salva2d::object::interaction_groups::InteractionGroups as SalvaInteractionGroups;
use salva2d::object::{Boundary, Fluid, FluidHandle};
use salva2d::sampling::shape_surface_ray_sample;
use salva2d::solver::XSPHViscosity;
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

struct SweepCollider<'a> {
    shape: &'a dyn rapier2d::parry::shape::Shape,
    body: Option<&'a RigidBody>,
    current: rapier2d::math::Pose,
    motion: NonlinearRigidMotion,
    swept_aabb: rapier2d::parry::bounding_volume::Aabb,
}

impl<'a> SweepCollider<'a> {
    fn new(
        shape: &'a dyn rapier2d::parry::shape::Shape,
        body: Option<&'a RigidBody>,
        previous: rapier2d::math::Pose,
        current: rapier2d::math::Pose,
        particle_radius: f32,
    ) -> Self {
        let motion = NonlinearRigidMotion::new(
            previous,
            Vector::ZERO,
            current.translation - previous.translation,
            shortest_angle(previous.rotation.angle(), current.rotation.angle()),
        );
        let mut swept_aabb = shape.compute_aabb(&previous);
        swept_aabb.merge(&shape.compute_aabb(&current));
        Self {
            shape,
            body,
            current,
            motion,
            swept_aabb: swept_aabb.loosened(particle_radius),
        }
    }
}

fn bodies_fixed_to_static(scene: &Scene) -> HashSet<ObjectId> {
    let mut fixed: HashSet<_> = scene
        .bodies
        .iter()
        .filter(|body| body.body_type == BodyType::Static)
        .map(|body| body.id)
        .collect();
    loop {
        let mut changed = false;
        for joint in scene
            .joints
            .iter()
            .filter(|joint| matches!(joint.kind, JointKind::Fixed))
        {
            match (joint.body_a, joint.body_b) {
                (None, Some(id)) | (Some(id), None) => {
                    changed |= fixed.insert(id);
                }
                (Some(a), Some(b)) if fixed.contains(&a) || fixed.contains(&b) => {
                    changed |= fixed.insert(a);
                    changed |= fixed.insert(b);
                }
                _ => {}
            }
        }
        if !changed {
            return fixed;
        }
    }
}

pub struct Physics {
    pub world: PhysicsWorld,
    handles: HashMap<ObjectId, RigidBodyHandle>,
    colliders: HashMap<ObjectId, ColliderHandle>,
    large_static: HashSet<ObjectId>,
    background: RigidBodyHandle,
    previous: HashMap<ObjectId, Pose>,
    current: HashMap<ObjectId, Pose>,
    fluids: FluidsPipeline,
    fluid_handles: HashMap<ObjectId, FluidHandle>,
    fluid_previous: HashMap<ObjectId, Vec<Vec2>>,
    fluid_current: HashMap<ObjectId, Vec<Vec2>>,
}

impl Physics {
    fn configure_world(world: &mut PhysicsWorld) {
        world.integration_parameters.dt = FIXED_DT;
    }

    pub fn new(scene: &Scene) -> Self {
        let mut world = PhysicsWorld::new();
        Self::configure_world(&mut world);
        let background = world.insert_body(RigidBodyBuilder::fixed());
        let mut physics = Self {
            world,
            handles: HashMap::new(),
            colliders: HashMap::new(),
            large_static: HashSet::new(),
            background,
            previous: HashMap::new(),
            current: HashMap::new(),
            fluids: FluidsPipeline::new(scene.fluid_particle_radius, 2.0),
            fluid_handles: HashMap::new(),
            fluid_previous: HashMap::new(),
            fluid_current: HashMap::new(),
        };
        physics.rebuild(scene);
        physics
    }

    pub fn rebuild(&mut self, scene: &Scene) {
        self.world = PhysicsWorld::new();
        self.world.gravity = vector(scene.gravity);
        Self::configure_world(&mut self.world);
        self.background = self.world.insert_body(RigidBodyBuilder::fixed());
        self.handles.clear();
        self.colliders.clear();
        self.large_static.clear();
        self.previous.clear();
        self.current.clear();
        self.fluids = FluidsPipeline::new(scene.fluid_particle_radius, 2.0);
        self.fluids.liquid_world.boundary_force_coefficient =
            scene.fluid_boundary_force_coefficient;
        self.fluid_handles.clear();
        self.fluid_previous.clear();
        self.fluid_current.clear();
        let couple_fluids = !scene.fluids.is_empty();

        let fixed = bodies_fixed_to_static(scene);
        let spring_bodies: HashSet<_> = scene
            .joints
            .iter()
            .filter(|joint| matches!(joint.kind, JointKind::Spring { .. }))
            .flat_map(|joint| [joint.body_a, joint.body_b])
            .flatten()
            .collect();
        for body in &scene.bodies {
            let builder = if body.body_type == BodyType::Static || fixed.contains(&body.id) {
                RigidBodyBuilder::fixed()
            } else {
                RigidBodyBuilder::dynamic()
            };
            let rigid_body = builder
                .translation(vector(body.position))
                .rotation(body.rotation)
                .linvel(vector(body.linear_velocity))
                .angvel(body.angular_velocity)
                .ccd_enabled(body.ccd)
                .additional_solver_iterations(if spring_bodies.contains(&body.id) {
                    0
                } else {
                    scene.solver_iterations.saturating_sub(1) as usize
                })
                .build();
            let Some(collider) = collider(body) else {
                continue;
            };
            let (local_min, local_max) = body.shape.local_bounds();
            let oversized_static = (body.body_type == BodyType::Static || fixed.contains(&body.id))
                && (local_max.x - local_min.x > 64.0 || local_max.y - local_min.y > 64.0);
            if oversized_static {
                self.large_static.insert(body.id);
            }
            let sampling = couple_fluids.then(|| {
                let points = if oversized_static {
                    contact_surface_samples(&collider, scene)
                } else {
                    shape_surface_ray_sample(collider.shape(), scene.fluid_particle_radius)
                        .unwrap_or_default()
                };
                ColliderSampling::StaticSampling(points)
            });
            let (handle, collider_handle) = self.world.insert(rigid_body, collider);
            self.handles.insert(body.id, handle);
            self.colliders.insert(body.id, collider_handle);
            if let Some(sampling) = sampling {
                let boundary = self
                    .fluids
                    .liquid_world
                    .add_boundary(Boundary::new(Vec::new(), SalvaInteractionGroups::all()));
                self.fluids
                    .coupling
                    .register_coupling(boundary, collider_handle, sampling);
            }
            let pose = Pose {
                position: body.position,
                rotation: body.rotation,
            };
            self.previous.insert(body.id, pose);
            self.current.insert(body.id, pose);
        }
        for region in &scene.fluids {
            let positions = region
                .particles
                .iter()
                .map(|particle| SalvaVector::new(particle.position.x, particle.position.y))
                .collect();
            let mut fluid = Fluid::new(
                positions,
                scene.fluid_particle_radius,
                region.density,
                SalvaInteractionGroups::all(),
            );
            fluid.nonpressure_forces.push(Box::new(XSPHViscosity::new(
                region.viscosity,
                region.viscosity,
            )));
            fluid.velocities = region
                .particles
                .iter()
                .map(|particle| SalvaVector::new(particle.velocity.x, particle.velocity.y))
                .collect();
            let handle = self.fluids.liquid_world.add_fluid(fluid);
            self.fluid_handles.insert(region.id, handle);
            let positions = region
                .particles
                .iter()
                .map(|particle| particle.position)
                .collect::<Vec<_>>();
            self.fluid_previous.insert(region.id, positions.clone());
            self.fluid_current.insert(region.id, positions);
        }

        for joint in &scene.joints {
            let handle_a = self.handle_or_background(joint.body_a);
            let handle_b = self.handle_or_background(joint.body_b);
            let (Some(handle_a), Some(handle_b)) = (handle_a, handle_b) else {
                continue;
            };
            match joint.kind {
                JointKind::Revolute {
                    motor_enabled,
                    motor_speed,
                    motor_torque,
                } => {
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
                JointKind::Fixed => {
                    let rotation = |id: Option<ObjectId>| {
                        id.and_then(|id| scene.body(id))
                            .map_or(0.0, |body| body.rotation)
                    };
                    let frame = |anchor, rotation: f32| {
                        rapier2d::math::Pose::from_parts(vector(anchor), Rot2::new(-rotation))
                    };
                    let builder = FixedJointBuilder::new()
                        .local_frame1(frame(joint.anchor_a, rotation(joint.body_a)))
                        .local_frame2(frame(joint.anchor_b, rotation(joint.body_b)))
                        .contacts_enabled(false);
                    self.world.insert_impulse_joint(handle_a, handle_b, builder);
                }
                JointKind::Spring { .. } => continue,
            }
        }
    }

    fn refresh_large_static_sampling(&mut self, scene: &Scene) {
        for id in &self.large_static {
            let Some(collider_handle) = self.colliders.get(id).copied() else {
                continue;
            };
            let Some(collider) = self.world.colliders.get(collider_handle) else {
                continue;
            };
            let points = contact_surface_samples(collider, scene);
            if let Some(entry) = self.fluids.coupling.entries.get_mut(&collider_handle) {
                entry.sampling_method = ColliderSampling::StaticSampling(points);
            }
        }
    }

    fn collider_poses(&self) -> HashMap<ColliderHandle, rapier2d::math::Pose> {
        self.colliders
            .values()
            .filter_map(|handle| {
                self.world
                    .colliders
                    .get(*handle)
                    .map(|collider| (*handle, *collider.position()))
            })
            .collect()
    }

    fn fluid_particle_positions(&self) -> HashMap<FluidHandle, Vec<SalvaVector<f32>>> {
        self.fluid_handles
            .values()
            .filter_map(|handle| {
                self.fluids
                    .liquid_world
                    .fluids()
                    .get(*handle)
                    .map(|fluid| (*handle, fluid.positions.clone()))
            })
            .collect()
    }

    fn collide_fluids_with_swept_solids(
        &mut self,
        previous_colliders: &HashMap<ColliderHandle, rapier2d::math::Pose>,
        previous_fluids: &HashMap<FluidHandle, Vec<SalvaVector<f32>>>,
        particle_radius: f32,
    ) {
        let mut colliders = Vec::new();
        for (_, handle) in self
            .colliders
            .iter()
            .filter(|(id, _)| !self.large_static.contains(*id))
        {
            let Some(previous) = previous_colliders.get(handle).copied() else {
                continue;
            };
            let Some(collider) = self.world.colliders.get(*handle) else {
                continue;
            };
            let current = *collider.position();
            let body = collider
                .parent()
                .and_then(|parent| self.world.bodies.get(parent));
            if let Some(compound) = collider.shape().as_compound() {
                for (local, shape) in compound.shapes() {
                    colliders.push(SweepCollider::new(
                        shape.as_ref(),
                        body,
                        previous * *local,
                        current * *local,
                        particle_radius,
                    ));
                }
            } else {
                colliders.push(SweepCollider::new(
                    collider.shape(),
                    body,
                    previous,
                    current,
                    particle_radius,
                ));
            }
        }
        let ball = Ball::new(particle_radius);
        for handle in self.fluid_handles.values() {
            let (Some(previous_positions), Some(fluid)) = (
                previous_fluids.get(handle),
                self.fluids.liquid_world.fluids_mut().get_mut(*handle),
            ) else {
                continue;
            };
            for index in 0..fluid.positions.len() {
                if fluid.deleted_particles_mask()[index] {
                    continue;
                }
                let Some(start) = previous_positions.get(index).copied() else {
                    continue;
                };
                for _ in 0..3 {
                    let mut corrected = false;
                    for SweepCollider {
                        shape,
                        body,
                        current,
                        motion: wall_motion,
                        swept_aabb: wall_aabb,
                    } in &colliders
                    {
                        let end = fluid.positions[index];
                        let particle_aabb = rapier2d::parry::bounding_volume::Aabb::new(
                            Vector::new(start.x.min(end.x), start.y.min(end.y)),
                            Vector::new(start.x.max(end.x), start.y.max(end.y)),
                        )
                        .loosened(particle_radius);
                        if !wall_aabb.intersects(&particle_aabb) {
                            continue;
                        }
                        let particle_motion = NonlinearRigidMotion::new(
                            rapier2d::math::Pose::translation(start.x, start.y),
                            Vector::ZERO,
                            vector(salva_vec2(end - start)),
                            0.0,
                        );
                        let Ok(Some(hit)) = cast_shapes_nonlinear(
                            wall_motion,
                            *shape,
                            &particle_motion,
                            &ball,
                            0.0,
                            1.0,
                            true,
                        ) else {
                            continue;
                        };
                        if hit.normal1.length() <= f32::EPSILON {
                            continue;
                        }
                        let (local_contact, local_normal) = if hit.time_of_impact <= f32::EPSILON {
                            let (projection, _) = shape.project_point_and_get_feature(
                                &wall_motion.start,
                                vector(salva_vec2(start)),
                            );
                            let offset = vector(salva_vec2(start)) - projection.point;
                            let distance = offset.length();
                            if distance > f32::EPSILON {
                                let direction = offset / distance;
                                let normal = if projection.is_inside {
                                    -direction
                                } else {
                                    direction
                                };
                                (
                                    wall_motion.start.inverse_transform_point(projection.point),
                                    wall_motion.start.rotation.inverse() * normal,
                                )
                            } else {
                                (hit.witness1, hit.normal1)
                            }
                        } else {
                            (hit.witness1, hit.normal1)
                        };
                        let contact = current.transform_point(local_contact);
                        let normal = current.rotation * local_normal;
                        let previous_contact = wall_motion.start.transform_point(local_contact);
                        let wall_displacement = contact - previous_contact;
                        let relative_displacement =
                            vector(salva_vec2(end - start)) - wall_displacement;
                        let tangent_displacement =
                            relative_displacement - normal * relative_displacement.dot(normal);
                        let corrected_position = contact
                            + normal * particle_radius
                            + tangent_displacement * (1.0 - hit.time_of_impact);
                        fluid.positions[index] =
                            SalvaVector::new(corrected_position.x, corrected_position.y);
                        let wall_velocity =
                            body.map_or(Vector::ZERO, |body| body.velocity_at_point(contact));
                        let relative_velocity =
                            vector(salva_vec2(fluid.velocities[index])) - wall_velocity;
                        let normal_speed = relative_velocity.dot(normal);
                        if normal_speed < 0.0 {
                            let velocity =
                                relative_velocity - normal * normal_speed + wall_velocity;
                            fluid.velocities[index] = SalvaVector::new(velocity.x, velocity.y);
                        }
                        corrected = true;
                    }
                    if !corrected {
                        break;
                    }
                }
            }
        }
    }

    fn collide_fluids_with_large_static(&mut self, particle_radius: f32) {
        let colliders: Vec<_> = self
            .large_static
            .iter()
            .filter_map(|id| self.colliders.get(id))
            .filter_map(|handle| self.world.colliders.get(*handle))
            .map(|collider| {
                let aabb = collider
                    .shape()
                    .compute_aabb(collider.position())
                    .loosened(particle_radius);
                (collider, aabb)
            })
            .collect();
        for fluid in self.fluids.liquid_world.fluids_mut().values_mut() {
            for index in 0..fluid.positions.len() {
                if fluid.deleted_particles_mask()[index] {
                    continue;
                }
                for (collider, aabb) in &colliders {
                    let position = fluid.positions[index];
                    let rapier_position = vector(salva_vec2(position));
                    if !aabb.contains_local_point(rapier_position) {
                        continue;
                    }
                    let (projection, _) = collider
                        .shape()
                        .project_point_and_get_feature(collider.position(), rapier_position);
                    let projected = SalvaVector::new(projection.point.x, projection.point.y);
                    let offset = position - projected;
                    let distance = offset.norm();
                    if distance <= f32::EPSILON {
                        continue;
                    }
                    let direction = offset / distance;
                    let (normal, signed_distance) = if projection.is_inside {
                        (-direction, -distance)
                    } else {
                        (direction, distance)
                    };
                    if signed_distance >= particle_radius {
                        continue;
                    }
                    fluid.positions[index] = projected + normal * particle_radius;
                    let normal_speed = fluid.velocities[index].dot(&normal);
                    if normal_speed < 0.0 {
                        fluid.velocities[index] -= normal * normal_speed;
                    }
                }
            }
        }
    }

    pub fn step(&mut self, scene: &mut Scene, mouse_drag: Option<MouseDrag>) -> usize {
        self.previous.clone_from(&self.current);
        self.fluid_previous.clone_from(&self.fluid_current);
        self.world.gravity = vector(scene.gravity);
        self.world.integration_parameters.num_solver_iterations = 1;
        self.world.integration_parameters.length_unit = scene.length_unit;
        self.world
            .integration_parameters
            .num_internal_pgs_iterations = scene.num_internal_pgs_iterations as usize;
        self.world
            .integration_parameters
            .num_internal_stabilization_iterations =
            scene.num_internal_stabilization_iterations as usize;
        self.world.integration_parameters.max_ccd_substeps = scene.max_ccd_substeps as usize;
        self.world
            .integration_parameters
            .normalized_prediction_distance = scene.normalized_prediction_distance;
        self.world
            .integration_parameters
            .normalized_allowed_linear_error = scene.normalized_allowed_linear_error;
        self.world.integration_parameters.dt = FIXED_DT / scene.substeps as f32;
        if !self.large_static.is_empty() && !self.fluid_handles.is_empty() {
            self.refresh_large_static_sampling(scene);
        }
        for _ in 0..scene.substeps {
            let previous_colliders =
                (!self.fluid_handles.is_empty()).then(|| self.collider_poses());
            self.apply_forces(scene, mouse_drag);
            self.world.step();
            if !self.fluid_handles.is_empty() {
                let previous_fluids = self.fluid_particle_positions();
                self.fluids.step(
                    &self.world.gravity,
                    self.world.integration_parameters.dt,
                    &self.world.colliders,
                    &mut self.world.bodies,
                );
                self.collide_fluids_with_large_static(scene.fluid_particle_radius);
                self.collide_fluids_with_swept_solids(
                    previous_colliders.as_ref().unwrap(),
                    &previous_fluids,
                    scene.fluid_particle_radius,
                );
            }
        }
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
        self.capture_fluid_positions();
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
            if let Some(collider) = self.colliders.remove(id)
                && let Some(boundary) = self.fluids.coupling.unregister_coupling(collider)
            {
                self.fluids.liquid_world.remove_boundary(boundary);
            }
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
            scene
                .tracers
                .retain(|tracer| !removed.contains(&tracer.body));
        }

        let mut removed_particles = 0;
        let mut empty_regions = Vec::new();
        for (id, handle) in &self.fluid_handles {
            let Some(fluid) = self.fluids.liquid_world.fluids_mut().get_mut(*handle) else {
                continue;
            };
            for index in 0..fluid.positions.len() {
                let position = salva_vec2(fluid.positions[index]);
                if !position.is_finite() || position.length_squared() > radius_squared {
                    fluid.delete_particle_at_next_timestep(index);
                    removed_particles += 1;
                }
            }
            if fluid
                .deleted_particles_mask()
                .iter()
                .all(|deleted| *deleted)
            {
                empty_regions.push(*id);
            }
        }
        for id in &empty_regions {
            if let Some(handle) = self.fluid_handles.remove(id) {
                self.fluids.liquid_world.remove_fluid(handle);
            }
            self.fluid_previous.remove(id);
            self.fluid_current.remove(id);
        }
        scene
            .fluids
            .retain(|region| !empty_regions.contains(&region.id));
        self.capture_fluid_positions();
        for (id, current) in &self.fluid_current {
            if self
                .fluid_previous
                .get(id)
                .is_some_and(|previous| previous.len() != current.len())
            {
                self.fluid_previous.insert(*id, current.clone());
            }
        }
        self.sync_fluids(scene, 1.0);
        removed.len() + removed_particles
    }

    fn capture_fluid_positions(&mut self) {
        for (id, handle) in &self.fluid_handles {
            let Some(fluid) = self.fluids.liquid_world.fluids().get(*handle) else {
                continue;
            };
            let positions = fluid
                .positions
                .iter()
                .zip(fluid.deleted_particles_mask())
                .filter(|(_, deleted)| !**deleted)
                .map(|(position, _)| salva_vec2(*position))
                .collect();
            self.fluid_current.insert(*id, positions);
        }
    }

    fn sync_fluids(&self, scene: &mut Scene, interpolation: f32) {
        for region in &mut scene.fluids {
            let (Some(handle), Some(current)) = (
                self.fluid_handles.get(&region.id),
                self.fluid_current.get(&region.id),
            ) else {
                continue;
            };
            let Some(fluid) = self.fluids.liquid_world.fluids().get(*handle) else {
                continue;
            };
            region
                .particles
                .resize_with(current.len(), || FluidParticle {
                    position: Vec2::ZERO,
                    velocity: Vec2::ZERO,
                });
            let mut runtime_index = 0;
            for (index, particle) in region.particles.iter_mut().enumerate() {
                while fluid
                    .deleted_particles_mask()
                    .get(runtime_index)
                    .is_some_and(|deleted| *deleted)
                {
                    runtime_index += 1;
                }
                if runtime_index >= fluid.positions.len() {
                    break;
                }
                let previous = self
                    .fluid_previous
                    .get(&region.id)
                    .and_then(|positions| positions.get(index))
                    .copied()
                    .unwrap_or(current[index]);
                particle.position = lerp_vec(previous, current[index], interpolation);
                particle.velocity = salva_vec2(fluid.velocities[runtime_index]);
                runtime_index += 1;
            }
        }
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
        self.sync_fluids(scene, interpolation);
    }

    pub fn rigid_body(&self, id: ObjectId) -> Option<&RigidBody> {
        self.world.bodies.get(*self.handles.get(&id)?)
    }

    pub fn world_point(&self, id: ObjectId, local_anchor: Vec2) -> Option<Vec2> {
        let body = self.rigid_body(id)?;
        Some(vec2(body.position().transform_point(vector(local_anchor))))
    }

    pub fn freeze_body(&mut self, id: ObjectId) {
        let Some(handle) = self.handles.get(&id).copied() else {
            return;
        };
        if let Some(body) = self.world.bodies.get_mut(handle) {
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(0.0, true);
        }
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
            let triangles = crate::model::triangulate_polygon(vertices)?;
            let mesh = rapier2d::parry::shape::TriMesh::new(points, triangles).ok()?;
            let compound = rapier2d::parry::shape::Compound::decompose_trimesh(&mesh)?;
            ColliderBuilder::new(SharedShape::new(compound))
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

fn contact_surface_samples(collider: &Collider, scene: &Scene) -> Vec<SalvaVector<f32>> {
    let support_distance = scene.fluid_particle_radius * 8.0;
    let aabb = collider
        .shape()
        .compute_aabb(collider.position())
        .loosened(support_distance);
    let mut points = Vec::new();
    for particle in scene.fluids.iter().flat_map(|fluid| &fluid.particles) {
        let position = vector(particle.position);
        if !aabb.contains_local_point(position) {
            continue;
        }
        let (projection, _) = collider
            .shape()
            .project_point_and_get_feature(collider.position(), position);
        if !projection.is_inside && (position - projection.point).length() > support_distance {
            continue;
        }
        let local = collider
            .position()
            .inverse_transform_point(projection.point);
        points.push(SalvaVector::new(local.x, local.y));
    }
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then_with(|| a.y.total_cmp(&b.y)));
    points.dedup();
    points
}

fn vector(value: Vec2) -> Vector {
    Vector::new(value.x, value.y)
}

fn vec2(value: Vector) -> Vec2 {
    Vec2::new(value.x, value.y)
}

fn salva_vec2(value: SalvaVector<f32>) -> Vec2 {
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
    use crate::model::Joint;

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
    fn physics_accuracy_settings_reach_rapier() {
        let mut scene = Scene {
            solver_iterations: 12,
            substeps: 4,
            length_unit: 100.0,
            num_internal_pgs_iterations: 7,
            num_internal_stabilization_iterations: 3,
            max_ccd_substeps: 9,
            normalized_prediction_distance: 0.08,
            normalized_allowed_linear_error: 0.04,
            ..Scene::default()
        };
        scene
            .bodies
            .push(Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO));
        let mut physics = Physics::new(&scene);
        physics.step(&mut scene, None);
        assert_eq!(
            physics.world.integration_parameters.num_solver_iterations,
            1
        );
        assert_eq!(
            physics
                .rigid_body(1)
                .unwrap()
                .additional_solver_iterations(),
            11
        );
        assert!((physics.world.integration_parameters.dt - FIXED_DT / 4.0).abs() < 0.0000001);
        assert_eq!(physics.world.integration_parameters.length_unit, 100.0);
        assert_eq!(
            physics
                .world
                .integration_parameters
                .num_internal_pgs_iterations,
            7
        );
        assert_eq!(
            physics
                .world
                .integration_parameters
                .num_internal_stabilization_iterations,
            3
        );
        assert_eq!(physics.world.integration_parameters.max_ccd_substeps, 9);
        assert_eq!(
            physics
                .world
                .integration_parameters
                .normalized_prediction_distance,
            0.08
        );
        assert_eq!(
            physics
                .world
                .integration_parameters
                .normalized_allowed_linear_error,
            0.04
        );
    }

    fn spring_total_energy(physics: &Physics, scene: &Scene) -> f32 {
        let body = physics.rigid_body(1).unwrap();
        let joint = &scene.joints[0];
        let JointKind::Spring {
            rest_length,
            stiffness,
            ..
        } = &joint.kind
        else {
            unreachable!()
        };
        let position = body.translation();
        let displacement = (position - vector(joint.anchor_a)).length();
        let mass = body.mass();
        let translational = 0.5 * mass * body.linvel().length_squared();
        let rotational =
            0.5 * body.mass_properties().effective_angular_inertia() * body.angvel().powi(2);
        let spring = 0.5 * stiffness * (displacement - rest_length).powi(2);
        let gravitational = -mass * vector(scene.gravity).dot(position);
        translational + rotational + spring + gravitational
    }

    fn spring_energy_drift(substeps: u32) -> f32 {
        let mut scene = crate::examples::spring();
        scene.substeps = substeps;
        let JointKind::Spring { damping, .. } = &mut scene.joints[0].kind else {
            unreachable!()
        };
        *damping = 0.0;
        let mut physics = Physics::new(&scene);
        let initial = spring_total_energy(&physics, &scene);
        for _ in 0..600 {
            physics.step(&mut scene, None);
        }
        (spring_total_energy(&physics, &scene) - initial).abs()
    }

    #[test]
    fn substepping_reduces_spring_energy_drift() {
        let baseline = spring_energy_drift(1);
        let improved = spring_energy_drift(4);
        assert!(
            improved < baseline * 0.5,
            "energy drift was {baseline} with one step and {improved} with four substeps"
        );
    }

    #[test]
    fn solver_iterations_do_not_change_free_spring_motion() {
        let mut baseline: Option<(Vec2, Vec2, f32)> = None;
        for iterations in [1, 4, 16] {
            let mut scene = crate::examples::spring();
            scene.solver_iterations = iterations;
            let JointKind::Spring { damping, .. } = &mut scene.joints[0].kind else {
                unreachable!()
            };
            *damping = 0.0;
            let mut physics = Physics::new(&scene);
            for _ in 0..600 {
                physics.step(&mut scene, None);
            }
            let body = physics.rigid_body(1).unwrap();
            let state = (
                vec2(body.translation()),
                vec2(body.linvel()),
                spring_total_energy(&physics, &scene),
            );
            if let Some((position, velocity, energy)) = baseline {
                assert!((state.0 - position).length() < 0.00001);
                assert!((state.1 - velocity).length() < 0.00001);
                assert!((state.2 - energy).abs() < 0.00001);
            } else {
                baseline = Some(state);
            }
        }
    }

    #[test]
    fn freeze_stops_linear_and_angular_motion() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        let mut body = Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        body.linear_velocity = Vec2::new(2.0, -1.0);
        body.angular_velocity = 3.0;
        scene.bodies.push(body);
        let mut physics = Physics::new(&scene);

        scene.bodies[0].linear_velocity = Vec2::ZERO;
        scene.bodies[0].angular_velocity = 0.0;
        physics.freeze_body(1);
        physics.rebuild(&scene);
        for _ in 0..60 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        assert_eq!(scene.bodies[0].position, Vec2::ZERO);
        assert_eq!(scene.bodies[0].rotation, 0.0);
        assert_eq!(scene.bodies[0].linear_velocity, Vec2::ZERO);
        assert_eq!(scene.bodies[0].angular_velocity, 0.0);
    }

    #[test]
    fn live_rebuild_preserves_motion_and_simulation_continuity() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        let mut body = Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        body.linear_velocity = Vec2::new(1.0, 0.5);
        body.angular_velocity = 0.5;
        scene.bodies.push(body);
        let mut physics = Physics::new(&scene);
        for _ in 0..30 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        let expected_position = scene.bodies[0].position;
        let expected_velocity = scene.bodies[0].linear_velocity;

        scene.bodies.push(Body::new(
            2,
            Shape::Circle { radius: 0.25 },
            Vec2::new(4.0, 0.0),
        ));
        physics.rebuild(&scene);
        let body = physics.rigid_body(1).unwrap();
        assert!((vec2(body.translation()) - expected_position).length() < 0.00001);
        assert!((vec2(body.linvel()) - expected_velocity).length() < 0.00001);
        assert!(physics.rigid_body(2).is_some());

        for _ in 0..30 {
            physics.step(&mut scene, None);
        }
        let position = physics.rigid_body(1).unwrap().translation();
        assert!(
            (vec2(position) - (expected_position + expected_velocity * 0.25)).length() < 0.0001
        );
    }

    #[test]
    fn concave_polygon_uses_exact_convex_parts_and_mass() {
        let vertices = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(1.0, 1.0),
            Vec2::new(1.0, 2.0),
            Vec2::new(0.0, 2.0),
        ];
        let mut body = Body::new(1, Shape::Polygon { vertices }, Vec2::ZERO);
        body.density = 2.0;
        let collider = collider(&body).unwrap();
        let compound = collider.shape().as_compound().unwrap();
        assert!(compound.shapes().len() > 1);

        let mut scene = Scene::default();
        scene.bodies.push(body);
        let physics = Physics::new(&scene);
        let mass = physics.rigid_body(1).unwrap().mass();
        assert!((mass - 6.0).abs() < 0.0001, "mass was {mass}");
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
    fn pendulum_initial_velocity_starts_swinging() {
        let mut scene = crate::examples::pendulum();
        let mut physics = Physics::new(&scene);
        for _ in 0..30 {
            physics.step(&mut scene, None);
        }
        let angle = physics.rigid_body(1).unwrap().rotation().angle();
        assert!(angle > 0.1, "pendulum angle was {angle}");
    }

    #[test]
    fn revolute_motor_drives_suspended_body() {
        let mut scene = crate::examples::pendulum();
        let JointKind::Revolute { motor_enabled, .. } = &mut scene.joints[0].kind else {
            unreachable!()
        };
        *motor_enabled = true;
        let mut physics = Physics::new(&scene);
        let mut speed = 0.0_f32;
        for _ in 0..240 {
            physics.step(&mut scene, None);
            speed = speed.max(physics.rigid_body(1).unwrap().angvel().abs());
        }
        assert!(
            speed > 0.5,
            "maximum motor-driven angular speed was {speed}"
        );
    }

    #[test]
    fn glued_bodies_move_together() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        for (id, x) in [(1, -1.0), (2, 1.0)] {
            scene.bodies.push(Body::new(
                id,
                Shape::Box {
                    half_extents: Vec2::new(0.5, 0.5),
                },
                Vec2::new(x, 0.0),
            ));
        }
        scene.joints.push(Joint {
            id: 3,
            body_a: Some(1),
            body_b: Some(2),
            anchor_a: Vec2::new(0.5, 0.0),
            anchor_b: Vec2::new(-0.5, 0.0),
            kind: JointKind::Fixed,
            color: [200, 170, 255, 255],
            glue_marker_size: Some(0.25),
            axle_marker_size: None,
        });
        let mut physics = Physics::new(&scene);
        for _ in 0..120 {
            physics.step(
                &mut scene,
                Some(MouseDrag {
                    body: 1,
                    local_anchor: Vec2::ZERO,
                    target: Vec2::new(0.0, 2.0),
                }),
            );
        }
        assert!(physics.rigid_body(2).unwrap().translation().y > 0.5);
    }

    #[test]
    fn background_glue_gives_collision_targets_infinite_effective_mass() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        let mut target = Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        target.friction = 0.0;
        target.restitution = 1.0;
        scene.bodies.push(target);
        let mut projectile = Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(-2.0, 0.0));
        projectile.linear_velocity = Vec2::new(2.0, 0.0);
        projectile.friction = 0.0;
        projectile.restitution = 1.0;
        scene.bodies.push(projectile);
        scene.joints.push(Joint {
            id: 3,
            body_a: None,
            body_b: Some(1),
            anchor_a: Vec2::ZERO,
            anchor_b: Vec2::ZERO,
            kind: JointKind::Fixed,
            color: [200, 170, 255, 255],
            glue_marker_size: None,
            axle_marker_size: None,
        });
        let mut physics = Physics::new(&scene);
        assert!(!physics.rigid_body(1).unwrap().is_dynamic());
        for _ in 0..120 {
            physics.step(&mut scene, None);
        }
        assert_eq!(physics.rigid_body(1).unwrap().translation(), Vector::ZERO);
        assert!(physics.rigid_body(2).unwrap().linvel().x < 0.0);

        scene.joints.clear();
        physics.rebuild(&scene);
        assert!(physics.rigid_body(1).unwrap().is_dynamic());
    }

    #[test]
    fn glue_chains_to_background_are_fixed() {
        let mut scene = Scene::default();
        for (id, x) in [(1, 0.0), (2, 2.0)] {
            scene.bodies.push(Body::new(
                id,
                Shape::Circle { radius: 0.5 },
                Vec2::new(x, 0.0),
            ));
        }
        for (id, body_a, body_b) in [(3, None, Some(1)), (4, Some(1), Some(2))] {
            scene.joints.push(Joint {
                id,
                body_a,
                body_b,
                anchor_a: Vec2::ZERO,
                anchor_b: Vec2::ZERO,
                kind: JointKind::Fixed,
                color: [200, 170, 255, 255],
                glue_marker_size: None,
                axle_marker_size: None,
            });
        }
        let physics = Physics::new(&scene);
        assert!(!physics.rigid_body(1).unwrap().is_dynamic());
        assert!(!physics.rigid_body(2).unwrap().is_dynamic());
    }

    #[test]
    fn kill_radius_removes_body_and_attached_constraints() {
        let mut scene = crate::examples::pendulum();
        scene.kill_radius = Some(1.0);
        scene.tracers.push(crate::model::Tracer {
            id: scene.next_id(),
            body: 2,
            local_anchor: Vec2::ZERO,
            color: [50, 175, 180, 255],
            stroke_width: 2.0,
            duration: 10.0,
        });
        let mut physics = Physics::new(&scene);
        assert_eq!(physics.step(&mut scene, None), 2);
        assert!(scene.bodies.is_empty());
        assert!(scene.joints.is_empty());
        assert!(scene.tracers.is_empty());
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

    fn single_particle_wall_scene(wall_position: Vec2, particle_position: Vec2) -> Scene {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            substeps: 2,
            fluid_particle_radius: 0.02,
            ..Scene::default()
        };
        let mut wall = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(0.15, 1.0),
            },
            wall_position,
        );
        wall.body_type = BodyType::Static;
        scene.bodies.push(wall);
        scene.fluids.push(crate::model::FluidRegion {
            id: 2,
            name: "Liquid".into(),
            density: 1000.0,
            viscosity: crate::model::DEFAULT_FLUID_VISCOSITY,
            color: [60, 140, 240, 220],
            particles: vec![FluidParticle {
                position: particle_position,
                velocity: Vec2::ZERO,
            }],
        });
        scene
    }

    #[test]
    fn fast_fine_particle_cannot_cross_a_wall() {
        let mut scene = single_particle_wall_scene(Vec2::ZERO, Vec2::new(-0.5, 0.0));
        scene.fluids[0].particles[0].velocity = Vec2::new(100.0, 20.0);
        let mut physics = Physics::new(&scene);
        physics.step(&mut scene, None);
        physics.sync_scene(&mut scene, 1.0);
        let particle = scene.fluids[0].particles[0];
        assert!(
            particle.position.x <= -0.169,
            "particle ended at {:?}",
            particle.position
        );
        assert!(particle.position.y > 0.1, "wall pinned tangential motion");
        assert!((particle.velocity.y - 20.0).abs() < 1.0e-4);
    }

    #[test]
    fn moving_wall_cannot_cross_a_stationary_fine_particle() {
        let mut scene = single_particle_wall_scene(Vec2::new(-0.5, 0.0), Vec2::ZERO);
        scene.fluid_boundary_force_coefficient = 0.0;
        let wall = scene.body_mut(1).unwrap();
        wall.body_type = BodyType::Dynamic;
        wall.linear_velocity = Vec2::new(100.0, 0.0);
        let mut physics = Physics::new(&scene);
        physics.step(&mut scene, None);
        physics.sync_scene(&mut scene, 1.0);
        let wall_x = physics.rigid_body(1).unwrap().translation().x;
        let position = scene.fluids[0].particles[0].position;
        assert!(
            position.x >= wall_x + 0.169,
            "particle ended at {position:?}, wall center {wall_x}"
        );
    }

    fn fine_tank_scene() -> Scene {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            substeps: 2,
            fluid_particle_radius: 0.02,
            ..Scene::default()
        };
        let mut tank = Body::new(
            1,
            Shape::Polygon {
                vertices: vec![
                    Vec2::new(-2.0, 0.0),
                    Vec2::new(2.0, 0.0),
                    Vec2::new(2.0, 3.0),
                    Vec2::new(1.7, 3.0),
                    Vec2::new(1.7, 0.3),
                    Vec2::new(-1.7, 0.3),
                    Vec2::new(-1.7, 3.0),
                    Vec2::new(-2.0, 3.0),
                ],
            },
            Vec2::ZERO,
        );
        tank.body_type = BodyType::Static;
        scene.bodies.push(tank);
        scene.fluids.push(
            crate::model::FluidRegion::from_rect_with_radius(
                2,
                Vec2::new(-1.5, 0.5),
                Vec2::new(1.5, 2.0),
                0.02,
            )
            .unwrap(),
        );
        scene
    }

    fn assert_fine_tank_contains_liquid(scene: &Scene) {
        let tank = scene.body(1).unwrap();
        let escaped = scene.fluids[0]
            .particles
            .iter()
            .filter(|particle| {
                let local = tank.local_point(particle.position);
                (local.x < -1.8 || local.x > 1.8) && local.y < 3.0
            })
            .count();
        assert_eq!(escaped, 0, "{escaped} fine particles escaped the tank");
    }

    #[test]
    fn sloshing_fine_liquid_cannot_enter_concave_tank_walls() {
        let mut scene = fine_tank_scene();
        for particle in &mut scene.fluids[0].particles {
            particle.velocity = Vec2::new(12.0, 0.0);
        }
        let mut physics = Physics::new(&scene);
        for _ in 0..30 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        assert_fine_tank_contains_liquid(&scene);
    }

    #[test]
    fn moving_concave_tank_contains_fine_liquid_without_extra_substeps() {
        let mut scene = fine_tank_scene();
        scene.fluid_boundary_force_coefficient = 0.0;
        let tank = scene.body_mut(1).unwrap();
        tank.body_type = BodyType::Dynamic;
        tank.linear_velocity = Vec2::new(4.0, 0.0);
        let mut physics = Physics::new(&scene);
        for _ in 0..30 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        assert_eq!(physics.world.integration_parameters.dt, FIXED_DT / 2.0);
        assert_fine_tank_contains_liquid(&scene);
    }

    #[test]
    fn fluid_tank_contains_particles_and_couples_dynamic_bodies() {
        let mut scene = crate::examples::fluid_tank();
        let mut dry_scene = scene.clone();
        dry_scene.fluids.clear();
        let initial_static: Vec<_> = scene.bodies[..3].iter().map(|body| body.position).collect();
        let mut physics = Physics::new(&scene);
        let mut dry_physics = Physics::new(&dry_scene);

        for _ in 0..120 {
            physics.step(&mut scene, None);
            dry_physics.step(&mut dry_scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        dry_physics.sync_scene(&mut dry_scene, 1.0);

        for (index, expected) in initial_static.into_iter().enumerate() {
            assert_eq!(
                physics
                    .rigid_body(scene.bodies[index].id)
                    .unwrap()
                    .translation(),
                vector(expected)
            );
        }
        assert!(
            scene
                .fluids
                .iter()
                .flat_map(|fluid| &fluid.particles)
                .all(|particle| {
                    particle.position.is_finite()
                        && particle.velocity.is_finite()
                        && particle.position.x.abs() < 2.8
                        && particle.position.y > 0.0
                })
        );
        assert!(
            scene
                .body(4)
                .unwrap()
                .position
                .distance(dry_scene.body(4).unwrap().position)
                > 0.05,
            "fluid coupling did not change the dynamic body's trajectory"
        );
    }

    #[test]
    fn giant_ground_sampling_stays_local_and_tracks_fluid() {
        let mut scene = crate::examples::fluid_ground();
        let mut physics = Physics::new(&scene);
        assert!(physics.large_static.contains(&1));
        let samples = |physics: &Physics| {
            let collider = physics.colliders[&1];
            let entry = &physics.fluids.coupling.entries[&collider];
            match &entry.sampling_method {
                ColliderSampling::StaticSampling(points) => points.clone(),
                ColliderSampling::DynamicContactSampling => unreachable!(),
            }
        };
        let initial = samples(&physics);
        assert!(!initial.is_empty());
        assert!(
            initial.len() < 500,
            "sampled {} boundary points",
            initial.len()
        );

        for particle in &mut scene.fluids[0].particles {
            particle.position.x += 100.0;
        }
        physics.refresh_large_static_sampling(&scene);
        let moved = samples(&physics);
        assert!(moved.len() < 500);
        assert!(moved.iter().any(|point| point.x > 100.0));
        for particle in &mut scene.fluids[0].particles {
            particle.position.x += 100.0;
        }
        physics.refresh_large_static_sampling(&scene);
        let distant = samples(&physics);
        assert!(distant.len() < 500);
        assert!(distant.iter().any(|point| point.x > 150.0));

        let mut scene = crate::examples::fluid_ground();
        let mut physics = Physics::new(&scene);
        for _ in 0..60 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        let min_y = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.position.y)
            .fold(f32::INFINITY, f32::min);
        assert!(
            scene.fluids[0]
                .particles
                .iter()
                .all(|particle| particle.position.is_finite() && particle.position.y > -0.2),
            "minimum y {min_y}"
        );
    }

    #[test]
    fn ground_projection_recovers_particles_below_the_surface() {
        let scene = crate::examples::fluid_ground();
        let mut physics = Physics::new(&scene);
        let handle = physics.fluid_handles[&2];
        {
            let fluid = physics
                .fluids
                .liquid_world
                .fluids_mut()
                .get_mut(handle)
                .unwrap();
            fluid.positions[0] = SalvaVector::new(0.0, -1.0);
            fluid.velocities[0] = SalvaVector::new(0.0, -2.0);
        }

        physics.collide_fluids_with_large_static(scene.fluid_particle_radius);

        let fluid = physics.fluids.liquid_world.fluids().get(handle).unwrap();
        assert!(
            (fluid.positions[0].y - scene.fluid_particle_radius).abs() < 1.0e-5,
            "projected position {}",
            fluid.positions[0]
        );
        assert_eq!(fluid.velocities[0].y, 0.0);
    }

    #[test]
    fn fluid_spilling_from_a_container_stays_on_the_ground() {
        let mut scene = crate::examples::blank();
        for (id, half_extents, position) in [
            (2, Vec2::new(1.0, 0.15), Vec2::new(0.0, 0.15)),
            (3, Vec2::new(0.15, 0.75), Vec2::new(-0.85, 0.9)),
            (4, Vec2::new(0.15, 0.75), Vec2::new(0.85, 0.9)),
        ] {
            let mut body = Body::new(id, Shape::Box { half_extents }, position);
            body.body_type = BodyType::Static;
            scene.bodies.push(body);
        }
        scene.fluids.push(
            crate::model::FluidRegion::from_rect(
                scene.next_id(),
                Vec2::new(-0.6, 0.5),
                Vec2::new(0.6, 1.4),
            )
            .unwrap(),
        );
        let mut physics = Physics::new(&scene);
        for _ in 0..60 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);

        scene.bodies.retain(|body| body.id != 3 && body.id != 4);
        physics.rebuild(&scene);
        for _ in 0..240 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);

        let min_y = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.position.y)
            .fold(f32::INFINITY, f32::min);
        let max_abs_x = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.position.x.abs())
            .fold(0.0, f32::max);
        assert!(max_abs_x > 1.2, "fluid did not leave the container");
        assert!(min_y > -0.2, "spilled particles tunneled to y {min_y}");
    }

    #[test]
    fn zero_viscosity_keeps_boundary_contact_active() {
        let mut scene = crate::examples::fluid_ground();
        scene.fluids[0].viscosity = 0.0;
        let initial_min_y = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.position.y)
            .fold(f32::INFINITY, f32::min);
        let mut physics = Physics::new(&scene);
        assert!(!physics.fluids.coupling.entries.is_empty());

        for _ in 0..60 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        let min_y = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.position.y)
            .fold(f32::INFINITY, f32::min);
        assert!(min_y < initial_min_y);
        assert!(min_y > -0.2);
        assert!(!physics.fluids.coupling.entries.is_empty());
    }

    #[test]
    fn fluid_rebuild_preserves_particle_state() {
        let mut scene = crate::examples::fluid_tank();
        scene.fluid_boundary_force_coefficient = 0.25;
        let mut physics = Physics::new(&scene);
        for _ in 0..10 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        let snapshot = scene.clone();

        physics.rebuild(&snapshot);
        let mut restored = snapshot.clone();
        physics.sync_scene(&mut restored, 1.0);
        assert_eq!(restored.fluids, snapshot.fluids);
        assert_eq!(physics.fluids.liquid_world.boundary_force_coefficient, 0.25);
    }

    #[test]
    fn kill_radius_removes_fluid_particles_and_empty_regions() {
        let mut scene = Scene {
            kill_radius: Some(1.0),
            ..Scene::default()
        };
        let mut region =
            crate::model::FluidRegion::from_rect(1, Vec2::new(10.0, 0.0), Vec2::new(10.2, 0.2))
                .unwrap();
        region.particles[0].velocity = Vec2::new(1.0, 2.0);
        scene.fluids.push(region);
        let mut physics = Physics::new(&scene);

        let removed = physics.step(&mut scene, None);
        physics.sync_scene(&mut scene, 1.0);

        assert_eq!(removed, 1);
        assert!(scene.fluids.is_empty());
        assert!(physics.fluid_handles.is_empty());
        assert!(physics.fluid_current.is_empty());
    }

    #[test]
    fn ground_fluid_viscosity_limits_motion_without_tunneling() {
        let mut scene = crate::examples::fluid_ground();
        let mut physics = Physics::new(&scene);
        for _ in 0..240 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);
        let average_speed = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.velocity.length())
            .sum::<f32>()
            / scene.fluids[0].particles.len() as f32;
        let average_x = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.velocity.x.abs())
            .sum::<f32>()
            / scene.fluids[0].particles.len() as f32;
        let average_y = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.velocity.y.abs())
            .sum::<f32>()
            / scene.fluids[0].particles.len() as f32;
        let min_y = scene.fluids[0]
            .particles
            .iter()
            .map(|particle| particle.position.y)
            .fold(f32::INFINITY, f32::min);
        assert!(average_speed < 2.0, "average speed {average_speed}");
        assert!(average_x < 2.0, "average horizontal speed {average_x}");
        assert!(average_y < 0.5, "average vertical speed {average_y}");
        assert!(min_y > -0.2, "particles tunneled to y {min_y}");
    }

    #[test]
    fn distant_fluid_does_not_remove_local_ground_samples() {
        let mut scene = crate::examples::fluid_ground();
        scene.fluids[0].particles.push(FluidParticle {
            position: Vec2::new(200.0, 0.5),
            velocity: Vec2::ZERO,
        });
        let mut physics = Physics::new(&scene);
        let collider = physics.colliders[&1];
        let nearby_samples = |physics: &Physics| {
            let entry = &physics.fluids.coupling.entries[&collider];
            let ColliderSampling::StaticSampling(points) = &entry.sampling_method else {
                unreachable!()
            };
            points
                .iter()
                .filter(|point| point.x.abs() < 3.0 && (point.y - 250.0).abs() < 0.2)
                .count()
        };
        assert!(nearby_samples(&physics) > 0);

        scene.fluids[0].particles.last_mut().unwrap().position.x = -200.0;
        physics.refresh_large_static_sampling(&scene);
        assert!(nearby_samples(&physics) > 0);
    }

    #[test]
    fn rotating_fluid_boundaries_use_world_space_velocities() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            substeps: 1,
            fluid_boundary_force_coefficient: 0.0,
            ..Scene::default()
        };
        let mut body = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(0.6, 0.4),
            },
            Vec2::new(-20.0, 5.0),
        );
        body.rotation = 0.7;
        body.angular_velocity = 3.0;
        scene.bodies.push(body);
        scene.fluids.push(
            crate::model::FluidRegion::from_rect(2, Vec2::new(-21.0, 4.0), Vec2::new(-19.0, 6.0))
                .unwrap(),
        );
        let mut physics = Physics::new(&scene);
        physics.step(&mut scene, None);

        let collider = physics.colliders[&1];
        let entry = &physics.fluids.coupling.entries[&collider];
        let boundary = physics
            .fluids
            .liquid_world
            .boundaries()
            .get(entry.boundary)
            .unwrap();
        let body = physics.rigid_body(1).unwrap();
        assert!(!boundary.positions.is_empty());
        for (position, velocity) in boundary.positions.iter().zip(&boundary.velocities) {
            let expected = body.velocity_at_point(vector(salva_vec2(*position)));
            assert!((velocity.x - expected.x).abs() < 1.0e-4);
            assert!((velocity.y - expected.y).abs() < 1.0e-4);
        }
    }

    #[test]
    fn aligned_elastic_boxes_rebound_without_spurious_spin() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        for (id, x, velocity_x) in [(1, -2.0, 1.0), (2, 0.0, -1.0)] {
            let mut body = Body::new(
                id,
                Shape::Box {
                    half_extents: Vec2::new(0.15308702, 0.14721525),
                },
                Vec2::new(x, 2.0),
            );
            body.linear_velocity = Vec2::new(velocity_x, 0.0);
            body.friction = 0.0;
            body.restitution = 1.0;
            scene.bodies.push(body);
        }
        let mut physics = Physics::new(&scene);
        for _ in 0..150 {
            physics.step(&mut scene, None);
        }
        physics.sync_scene(&mut scene, 1.0);

        for (id, expected_x) in [(1, -1.0), (2, 1.0)] {
            let body = scene.body(id).unwrap();
            assert!(
                (body.linear_velocity.x - expected_x).abs() < 1.0e-3,
                "body {id} velocity {:?}",
                body.linear_velocity
            );
            assert!(body.linear_velocity.y.abs() < 1.0e-4);
            assert!(
                body.angular_velocity.abs() < 1.0e-3,
                "body {id} angular velocity {}",
                body.angular_velocity
            );
        }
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
