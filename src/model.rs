use serde::{Deserialize, Serialize};
use std::f32::consts::PI;
use std::ops::{Add, AddAssign, Div, Mul, Sub, SubAssign};

pub type ObjectId = u64;
pub const SCENE_VERSION: u32 = 1;
pub const COLLISION_LAYER_COUNT: u8 = 8;
pub const DEFAULT_COLLISION_LAYER: u8 = 1;
pub const DEFAULT_COLLISION_MASK: u8 = u8::MAX;

fn default_collision_layer() -> u8 {
    DEFAULT_COLLISION_LAYER
}

fn default_collision_mask() -> u8 {
    DEFAULT_COLLISION_MASK
}

pub const fn collision_layer_mask(layer: u8) -> u8 {
    if layer >= 1 && layer <= COLLISION_LAYER_COUNT {
        1 << (layer - 1)
    } else {
        0
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}

impl Vec2 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0 };

    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }

    pub fn length(self) -> f32 {
        self.length_squared().sqrt()
    }

    pub fn length_squared(self) -> f32 {
        self.x * self.x + self.y * self.y
    }

    pub fn cross(self, other: Self) -> f32 {
        self.x * other.y - self.y * other.x
    }

    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y
    }

    pub fn distance(self, other: Self) -> f32 {
        (self - other).length()
    }

    pub fn rotate(self, angle: f32) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self::new(self.x * cos - self.y * sin, self.x * sin + self.y * cos)
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    pub fn scaled(self, scale: Self) -> Self {
        Self::new(self.x * scale.x, self.y * scale.y)
    }
}

impl Add for Vec2 {
    type Output = Self;
    fn add(self, rhs: Self) -> Self::Output {
        Self::new(self.x + rhs.x, self.y + rhs.y)
    }
}

impl AddAssign for Vec2 {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl Sub for Vec2 {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self::Output {
        Self::new(self.x - rhs.x, self.y - rhs.y)
    }
}

impl SubAssign for Vec2 {
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

impl Mul<f32> for Vec2 {
    type Output = Self;
    fn mul(self, rhs: f32) -> Self::Output {
        Self::new(self.x * rhs, self.y * rhs)
    }
}

impl Div<f32> for Vec2 {
    type Output = Self;
    fn div(self, rhs: f32) -> Self::Output {
        Self::new(self.x / rhs, self.y / rhs)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct PolygonWithHoles {
    pub vertices: Vec<Vec2>,
    #[serde(default)]
    pub holes: Vec<Vec<Vec2>>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub enum Shape {
    Circle { radius: f32 },
    Box { half_extents: Vec2 },
    Polygon { vertices: Vec<Vec2> },
    MultiPolygon { polygons: Vec<PolygonWithHoles> },
}

impl Shape {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Circle { .. } => "Disk",
            Self::Box { .. } => "Box",
            Self::Polygon { .. } => "Polygon",
            Self::MultiPolygon { .. } => "Multi-polygon",
        }
    }

    pub fn icon(&self) -> &'static str {
        match self {
            Self::Circle { .. } => "●",
            Self::Box { .. } => "■",
            Self::Polygon { .. } | Self::MultiPolygon { .. } => "▲",
        }
    }

    pub fn icon_color(&self) -> [u8; 3] {
        match self {
            Self::Circle { .. } => [90, 210, 255],
            Self::Box { .. } => [255, 145, 100],
            Self::Polygon { .. } | Self::MultiPolygon { .. } => [190, 150, 255],
        }
    }

    pub fn local_bounds(&self) -> (Vec2, Vec2) {
        match self {
            Self::Circle { radius } => {
                let extent = Vec2::new(*radius, *radius);
                (Vec2::ZERO - extent, extent)
            }
            Self::Box { half_extents } => (Vec2::ZERO - *half_extents, *half_extents),
            Self::Polygon { vertices } => {
                let mut vertices = vertices.iter().copied();
                let first = vertices.next().unwrap_or(Vec2::ZERO);
                vertices.fold((first, first), |(min, max), point| {
                    (
                        Vec2::new(min.x.min(point.x), min.y.min(point.y)),
                        Vec2::new(max.x.max(point.x), max.y.max(point.y)),
                    )
                })
            }
            Self::MultiPolygon { polygons } => {
                let mut vertices = polygons
                    .iter()
                    .flat_map(|polygon| polygon.vertices.iter().copied());
                let first = vertices.next().unwrap_or(Vec2::ZERO);
                vertices.fold((first, first), |(min, max), point| {
                    (
                        Vec2::new(min.x.min(point.x), min.y.min(point.y)),
                        Vec2::new(max.x.max(point.x), max.y.max(point.y)),
                    )
                })
            }
        }
    }

    pub fn scaled(&self, scale: Vec2) -> Self {
        match self {
            Self::Circle { radius } => Self::Circle {
                radius: radius * scale.x.max(scale.y),
            },
            Self::Box { half_extents } => Self::Box {
                half_extents: half_extents.scaled(scale),
            },
            Self::Polygon { vertices } => Self::Polygon {
                vertices: vertices.iter().map(|point| point.scaled(scale)).collect(),
            },
            Self::MultiPolygon { polygons } => Self::MultiPolygon {
                polygons: polygons
                    .iter()
                    .map(|polygon| PolygonWithHoles {
                        vertices: polygon
                            .vertices
                            .iter()
                            .map(|point| point.scaled(scale))
                            .collect(),
                        holes: polygon
                            .holes
                            .iter()
                            .map(|hole| hole.iter().map(|point| point.scaled(scale)).collect())
                            .collect(),
                    })
                    .collect(),
            },
        }
    }

    pub fn area(&self) -> f32 {
        match self {
            Self::Circle { radius } => PI * radius * radius,
            Self::Box { half_extents } => 4.0 * half_extents.x * half_extents.y,
            Self::Polygon { vertices } => signed_area(vertices).abs(),
            Self::MultiPolygon { polygons } => polygons
                .iter()
                .map(|polygon| {
                    signed_area(&polygon.vertices).abs()
                        - polygon
                            .holes
                            .iter()
                            .map(|hole| signed_area(hole).abs())
                            .sum::<f32>()
                })
                .sum(),
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        match self {
            Self::Circle { radius } if radius.is_finite() && *radius >= 0.005 => Ok(()),
            Self::Circle { .. } => Err("Disk radius must be at least 0.005 m".into()),
            Self::Box { half_extents }
                if half_extents.is_finite()
                    && half_extents.x >= 0.005
                    && half_extents.y >= 0.005 =>
            {
                Ok(())
            }
            Self::Box { .. } => Err("Box sides must be at least 0.01 m".into()),
            Self::Polygon { vertices } => validate_polygon(vertices),
            Self::MultiPolygon { polygons } => {
                if polygons.is_empty() || polygons.len() > 64 {
                    return Err("A multi-polygon needs between 1 and 64 regions".into());
                }
                for polygon in polygons {
                    validate_polygon(&polygon.vertices)?;
                    if polygon.holes.len() > 64 {
                        return Err("A multi-polygon region cannot have more than 64 holes".into());
                    }
                    for hole in &polygon.holes {
                        validate_polygon(hole)?;
                        if hole
                            .iter()
                            .any(|point| !point_in_polygon(&polygon.vertices, *point))
                        {
                            return Err("A multi-polygon hole must lie inside its region".into());
                        }
                    }
                }
                Ok(())
            }
        }
    }

    pub fn contains(&self, point: Vec2) -> bool {
        match self {
            Self::Circle { radius } => point.length_squared() <= radius * radius,
            Self::Box { half_extents } => {
                point.x.abs() <= half_extents.x && point.y.abs() <= half_extents.y
            }
            Self::Polygon { vertices } => point_in_polygon(vertices, point),
            Self::MultiPolygon { polygons } => polygons.iter().any(|polygon| {
                point_in_polygon(&polygon.vertices, point)
                    && !polygon
                        .holes
                        .iter()
                        .any(|hole| point_in_polygon(hole, point))
            }),
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub enum BodyType {
    Dynamic,
    Static,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Body {
    pub id: ObjectId,
    pub name: String,
    pub shape: Shape,
    pub body_type: BodyType,
    pub position: Vec2,
    pub rotation: f32,
    pub linear_velocity: Vec2,
    pub angular_velocity: f32,
    pub density: f32,
    pub friction: f32,
    pub restitution: f32,
    pub color: [u8; 4],
    pub ccd: bool,
    #[serde(default = "default_collision_layer")]
    pub collision_layer: u8,
    #[serde(default = "default_collision_mask")]
    pub collision_mask: u8,
    #[serde(default)]
    pub attraction: bool,
}

impl Body {
    pub fn new(id: ObjectId, shape: Shape, position: Vec2) -> Self {
        Self {
            id,
            name: format!("{} {id}", shape.label()),
            shape,
            body_type: BodyType::Dynamic,
            position,
            rotation: 0.0,
            linear_velocity: Vec2::ZERO,
            angular_velocity: 0.0,
            density: 1000.0,
            friction: 0.5,
            restitution: 0.1,
            color: [83, 156, 214, 255],
            ccd: false,
            collision_layer: DEFAULT_COLLISION_LAYER,
            collision_mask: DEFAULT_COLLISION_MASK,
            attraction: false,
        }
    }

    pub fn local_point(&self, world: Vec2) -> Vec2 {
        (world - self.position).rotate(-self.rotation)
    }

    pub fn world_point(&self, local: Vec2) -> Vec2 {
        self.position + local.rotate(self.rotation)
    }

    pub fn contains(&self, world: Vec2) -> bool {
        self.shape.contains(self.local_point(world))
    }

    pub fn world_bounds(&self) -> (Vec2, Vec2) {
        match &self.shape {
            Shape::Circle { radius } => {
                let extent = Vec2::new(*radius, *radius);
                (self.position - extent, self.position + extent)
            }
            Shape::Box { half_extents } => self.world_bounds_for_points(
                [
                    Vec2::new(-half_extents.x, -half_extents.y),
                    Vec2::new(half_extents.x, -half_extents.y),
                    Vec2::new(half_extents.x, half_extents.y),
                    Vec2::new(-half_extents.x, half_extents.y),
                ]
                .into_iter(),
            ),
            Shape::Polygon { vertices } => self.world_bounds_for_points(vertices.iter().copied()),
            Shape::MultiPolygon { polygons } => self.world_bounds_for_points(
                polygons
                    .iter()
                    .flat_map(|polygon| polygon.vertices.iter().copied()),
            ),
        }
    }

    fn world_bounds_for_points(&self, points: impl Iterator<Item = Vec2>) -> (Vec2, Vec2) {
        let mut points = points.map(|point| self.world_point(point));
        let first = points.next().unwrap();
        points.fold((first, first), |(min, max), point| {
            (
                Vec2::new(min.x.min(point.x), min.y.min(point.y)),
                Vec2::new(max.x.max(point.x), max.y.max(point.y)),
            )
        })
    }

    pub fn mass(&self) -> f32 {
        if self.body_type == BodyType::Static {
            0.0
        } else {
            self.shape.area() * self.density
        }
    }

    pub fn set_mass(&mut self, mass: f32) {
        if self.body_type == BodyType::Dynamic {
            self.density = mass / self.shape.area();
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        self.shape.validate()?;
        if !self.position.is_finite()
            || !self.linear_velocity.is_finite()
            || !self.rotation.is_finite()
            || !self.angular_velocity.is_finite()
        {
            return Err(format!(
                "{} has a non-finite transform or velocity",
                self.name
            ));
        }
        if !self.density.is_finite() || self.density <= 0.0 {
            return Err(format!("{} must have positive density", self.name));
        }
        if !(1..=COLLISION_LAYER_COUNT).contains(&self.collision_layer) {
            return Err(format!(
                "{} has an invalid collision layer (expected 1–{COLLISION_LAYER_COUNT})",
                self.name
            ));
        }
        if !self.friction.is_finite()
            || self.friction < 0.0
            || !self.restitution.is_finite()
            || !(0.0..=1.0).contains(&self.restitution)
        {
            return Err(format!("{} has invalid material values", self.name));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub enum JointKind {
    Fixed,
    Revolute {
        motor_enabled: bool,
        motor_speed: f32,
        motor_torque: f32,
    },
    Spring {
        rest_length: f32,
        stiffness: f32,
        damping: f32,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Joint {
    pub id: ObjectId,
    pub body_a: Option<ObjectId>,
    pub body_b: Option<ObjectId>,
    pub anchor_a: Vec2,
    pub anchor_b: Vec2,
    pub kind: JointKind,
    #[serde(default = "default_joint_color")]
    pub color: [u8; 4],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub glue_marker_size: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axle_marker_size: Option<f32>,
}

pub const DEFAULT_GLUE_MARKER_SIZE: f32 = 0.12;
pub const DEFAULT_AXLE_MARKER_SIZE: f32 = 0.12;

fn default_joint_color() -> [u8; 4] {
    [0, 145, 155, 255]
}

pub const DEFAULT_TRACER_STROKE_WIDTH: f32 = 10.0;
pub const MIN_TRACER_STROKE_WIDTH: f32 = 0.25;
pub const MAX_TRACER_STROKE_WIDTH: f32 = 32.0;
pub const DEFAULT_TRACER_DURATION: f64 = 10.0;
pub const MIN_TRACER_DURATION: f64 = 0.1;
pub const MAX_TRACER_DURATION: f64 = 120.0;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Tracer {
    pub id: ObjectId,
    pub body: ObjectId,
    #[serde(default)]
    pub local_anchor: Vec2,
    #[serde(default = "default_tracer_color")]
    pub color: [u8; 4],
    #[serde(default = "default_tracer_stroke_width")]
    pub stroke_width: f32,
    #[serde(default = "default_tracer_duration")]
    pub duration: f64,
}

fn default_tracer_color() -> [u8; 4] {
    [50, 175, 180, 255]
}

fn default_tracer_stroke_width() -> f32 {
    DEFAULT_TRACER_STROKE_WIDTH
}

fn default_tracer_duration() -> f64 {
    DEFAULT_TRACER_DURATION
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct CameraState {
    pub center: Vec2,
    pub pixels_per_meter: f32,
}

pub const FLUID_PARTICLE_RADIUS: f32 = 0.04;
pub const DEFAULT_FLUID_VISCOSITY: f32 = 0.05;
pub const MAX_FLUID_PARTICLES_PER_REGION: usize = 5000;
pub const MAX_FLUID_PARTICLES: usize = 20000;

fn default_fluid_particle_radius() -> f32 {
    FLUID_PARTICLE_RADIUS
}

fn default_fluid_viscosity() -> f32 {
    DEFAULT_FLUID_VISCOSITY
}

fn default_fluid_boundary_force_coefficient() -> f32 {
    1.0
}

fn default_fluid_min_pressure_iterations() -> u32 {
    1
}

fn default_fluid_max_pressure_iterations() -> u32 {
    50
}

fn default_fluid_max_density_error() -> f32 {
    0.05
}

fn default_fluid_min_divergence_iterations() -> u32 {
    1
}

fn default_fluid_max_divergence_iterations() -> u32 {
    50
}

fn default_fluid_max_divergence_error() -> f32 {
    0.1
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
pub struct FluidParticle {
    pub position: Vec2,
    pub velocity: Vec2,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct FluidRegion {
    pub id: ObjectId,
    pub name: String,
    pub density: f32,
    #[serde(default = "default_fluid_viscosity")]
    pub viscosity: f32,
    pub color: [u8; 4],
    pub particles: Vec<FluidParticle>,
}

impl FluidRegion {
    #[cfg(test)]
    pub fn from_rect(id: ObjectId, min: Vec2, max: Vec2) -> Result<Self, String> {
        Self::from_rect_with_radius(id, min, max, FLUID_PARTICLE_RADIUS)
    }

    pub fn from_rect_with_radius(
        id: ObjectId,
        min: Vec2,
        max: Vec2,
        particle_radius: f32,
    ) -> Result<Self, String> {
        if !particle_radius.is_finite() || particle_radius <= 0.0 {
            return Err("Liquid particle radius must be positive and finite".into());
        }
        if !min.is_finite() || !max.is_finite() {
            return Err("Liquid region bounds must be finite".into());
        }
        if min.x > max.x || min.y > max.y {
            return Err("Liquid region bounds must not be reversed".into());
        }

        let spacing = 2.0 * particle_radius;
        let width = max.x - min.x;
        let height = max.y - min.y;
        if !width.is_finite() || !height.is_finite() {
            return Err("Liquid region dimensions must be finite".into());
        }
        if width < spacing || height < spacing {
            return Err("Liquid region must fit at least one particle".into());
        }

        let columns = (width / spacing).floor() as usize;
        let rows = (height / spacing).floor() as usize;
        let particle_count = columns
            .checked_mul(rows)
            .ok_or_else(|| "Liquid region has too many particles".to_string())?;
        if particle_count > MAX_FLUID_PARTICLES_PER_REGION {
            return Err(format!(
                "Liquid region cannot exceed {MAX_FLUID_PARTICLES_PER_REGION} particles"
            ));
        }

        let first_x = min.x + (width - (columns - 1) as f32 * spacing) * 0.5;
        let first_y = min.y + (height - (rows - 1) as f32 * spacing) * 0.5;
        let mut particles = Vec::with_capacity(particle_count);
        for row in 0..rows {
            for column in 0..columns {
                particles.push(FluidParticle {
                    position: Vec2::new(
                        first_x + column as f32 * spacing,
                        first_y + row as f32 * spacing,
                    ),
                    velocity: Vec2::ZERO,
                });
            }
        }

        Ok(Self {
            id,
            name: "Liquid".into(),
            density: 1000.0,
            viscosity: DEFAULT_FLUID_VISCOSITY,
            color: [60, 140, 240, 220],
            particles,
        })
    }
}

pub const DEFAULT_GRAVITATIONAL_CONSTANT: f32 = 0.01;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Scene {
    pub version: u32,
    pub name: String,
    pub gravity: Vec2,
    #[serde(default = "default_gravitational_constant")]
    pub gravitational_constant: f32,
    #[serde(default = "default_sky_top")]
    pub sky_top: [u8; 4],
    #[serde(default = "default_sky_bottom")]
    pub sky_bottom: [u8; 4],
    #[serde(default = "default_kill_radius")]
    pub kill_radius: Option<f32>,
    #[serde(default)]
    pub camera: Option<CameraState>,
    #[serde(default = "default_solver_iterations")]
    pub solver_iterations: u32,
    #[serde(default = "default_substeps")]
    pub substeps: u32,
    #[serde(default = "default_length_unit")]
    pub length_unit: f32,
    #[serde(default = "default_num_internal_pgs_iterations")]
    pub num_internal_pgs_iterations: u32,
    #[serde(default = "default_num_internal_stabilization_iterations")]
    pub num_internal_stabilization_iterations: u32,
    #[serde(default = "default_max_ccd_substeps")]
    pub max_ccd_substeps: u32,
    #[serde(default = "default_normalized_prediction_distance")]
    pub normalized_prediction_distance: f32,
    #[serde(default = "default_normalized_allowed_linear_error")]
    pub normalized_allowed_linear_error: f32,
    #[serde(default = "default_fluid_particle_radius")]
    pub fluid_particle_radius: f32,
    #[serde(default = "default_fluid_boundary_force_coefficient")]
    pub fluid_boundary_force_coefficient: f32,
    #[serde(default = "default_fluid_min_pressure_iterations")]
    pub fluid_min_pressure_iterations: u32,
    #[serde(default = "default_fluid_max_pressure_iterations")]
    pub fluid_max_pressure_iterations: u32,
    #[serde(default = "default_fluid_max_density_error")]
    pub fluid_max_density_error: f32,
    #[serde(default = "default_fluid_min_divergence_iterations")]
    pub fluid_min_divergence_iterations: u32,
    #[serde(default = "default_fluid_max_divergence_iterations")]
    pub fluid_max_divergence_iterations: u32,
    #[serde(default = "default_fluid_max_divergence_error")]
    pub fluid_max_divergence_error: f32,
    pub bodies: Vec<Body>,
    #[serde(default)]
    pub joints: Vec<Joint>,
    #[serde(default)]
    pub tracers: Vec<Tracer>,
    #[serde(default)]
    pub fluids: Vec<FluidRegion>,
}

fn default_gravitational_constant() -> f32 {
    DEFAULT_GRAVITATIONAL_CONSTANT
}

fn default_sky_top() -> [u8; 4] {
    [82, 164, 226, 255]
}

fn default_sky_bottom() -> [u8; 4] {
    [190, 222, 242, 255]
}

fn default_kill_radius() -> Option<f32> {
    Some(300.0)
}

fn default_solver_iterations() -> u32 {
    3
}

fn default_substeps() -> u32 {
    3
}

fn default_length_unit() -> f32 {
    1.0
}

fn default_num_internal_pgs_iterations() -> u32 {
    1
}

fn default_num_internal_stabilization_iterations() -> u32 {
    1
}

fn default_max_ccd_substeps() -> u32 {
    1
}

fn default_normalized_prediction_distance() -> f32 {
    0.0
}

fn default_normalized_allowed_linear_error() -> f32 {
    0.0001
}

impl Default for Scene {
    fn default() -> Self {
        Self {
            version: SCENE_VERSION,
            name: "Untitled".into(),
            gravity: Vec2::new(0.0, -9.81),
            gravitational_constant: default_gravitational_constant(),
            sky_top: default_sky_top(),
            sky_bottom: default_sky_bottom(),
            kill_radius: default_kill_radius(),
            camera: None,
            solver_iterations: default_solver_iterations(),
            substeps: default_substeps(),
            length_unit: default_length_unit(),
            num_internal_pgs_iterations: default_num_internal_pgs_iterations(),
            num_internal_stabilization_iterations: default_num_internal_stabilization_iterations(),
            max_ccd_substeps: default_max_ccd_substeps(),
            normalized_prediction_distance: default_normalized_prediction_distance(),
            normalized_allowed_linear_error: default_normalized_allowed_linear_error(),
            fluid_particle_radius: default_fluid_particle_radius(),
            fluid_boundary_force_coefficient: default_fluid_boundary_force_coefficient(),
            fluid_min_pressure_iterations: default_fluid_min_pressure_iterations(),
            fluid_max_pressure_iterations: default_fluid_max_pressure_iterations(),
            fluid_max_density_error: default_fluid_max_density_error(),
            fluid_min_divergence_iterations: default_fluid_min_divergence_iterations(),
            fluid_max_divergence_iterations: default_fluid_max_divergence_iterations(),
            fluid_max_divergence_error: default_fluid_max_divergence_error(),
            bodies: Vec::new(),
            joints: Vec::new(),
            tracers: Vec::new(),
            fluids: Vec::new(),
        }
    }
}

impl Scene {
    pub fn copy_settings_from(&mut self, other: &Self) {
        self.kill_radius = other.kill_radius;
        self.solver_iterations = other.solver_iterations;
        self.substeps = other.substeps;
        self.length_unit = other.length_unit;
        self.num_internal_pgs_iterations = other.num_internal_pgs_iterations;
        self.num_internal_stabilization_iterations = other.num_internal_stabilization_iterations;
        self.max_ccd_substeps = other.max_ccd_substeps;
        self.normalized_prediction_distance = other.normalized_prediction_distance;
        self.normalized_allowed_linear_error = other.normalized_allowed_linear_error;
        self.fluid_particle_radius = other.fluid_particle_radius;
        self.fluid_boundary_force_coefficient = other.fluid_boundary_force_coefficient;
        self.fluid_min_pressure_iterations = other.fluid_min_pressure_iterations;
        self.fluid_max_pressure_iterations = other.fluid_max_pressure_iterations;
        self.fluid_max_density_error = other.fluid_max_density_error;
        self.fluid_min_divergence_iterations = other.fluid_min_divergence_iterations;
        self.fluid_max_divergence_iterations = other.fluid_max_divergence_iterations;
        self.fluid_max_divergence_error = other.fluid_max_divergence_error;
    }

    pub fn body(&self, id: ObjectId) -> Option<&Body> {
        self.bodies.iter().find(|body| body.id == id)
    }

    pub fn body_mut(&mut self, id: ObjectId) -> Option<&mut Body> {
        self.bodies.iter_mut().find(|body| body.id == id)
    }

    pub fn next_id(&self) -> ObjectId {
        self.bodies
            .iter()
            .map(|body| body.id)
            .chain(self.joints.iter().map(|joint| joint.id))
            .chain(self.tracers.iter().map(|tracer| tracer.id))
            .chain(self.fluids.iter().map(|fluid| fluid.id))
            .max()
            .unwrap_or(0)
            + 1
    }

    pub fn hit_test(&self, world: Vec2) -> Option<ObjectId> {
        self.bodies
            .iter()
            .rev()
            .find(|body| body.contains(world))
            .map(|body| body.id)
    }

    pub fn hit_test_excluding(&self, world: Vec2, excluded: ObjectId) -> Option<ObjectId> {
        self.bodies
            .iter()
            .rev()
            .filter(|body| body.id != excluded)
            .find(|body| body.contains(world))
            .map(|body| body.id)
    }

    fn body_z_target(&self, id: ObjectId, forward: bool) -> Option<usize> {
        let index = self.bodies.iter().position(|body| body.id == id)?;
        let selected = &self.bodies[index];
        if forward {
            (index + 1..self.bodies.len())
                .find(|other| bodies_overlap(selected, &self.bodies[*other]))
        } else {
            (0..index)
                .rev()
                .find(|other| bodies_overlap(selected, &self.bodies[*other]))
        }
    }

    pub fn can_move_body_forward(&self, id: ObjectId) -> bool {
        self.body_z_target(id, true).is_some()
    }

    pub fn can_move_body_backward(&self, id: ObjectId) -> bool {
        self.body_z_target(id, false).is_some()
    }

    pub fn move_body_forward(&mut self, id: ObjectId) -> bool {
        let Some(other) = self.body_z_target(id, true) else {
            return false;
        };
        let index = self.bodies.iter().position(|body| body.id == id).unwrap();
        let body = self.bodies.remove(index);
        self.bodies.insert(other, body);
        true
    }

    pub fn move_body_backward(&mut self, id: ObjectId) -> bool {
        let Some(other) = self.body_z_target(id, false) else {
            return false;
        };
        let index = self.bodies.iter().position(|body| body.id == id).unwrap();
        let body = self.bodies.remove(index);
        self.bodies.insert(other, body);
        true
    }

    pub fn selection_bounds(&self, selected: &[ObjectId]) -> Option<(Vec2, Vec2)> {
        let mut bounds: Option<(Vec2, Vec2)> = None;
        for body in self
            .bodies
            .iter()
            .filter(|body| selected.contains(&body.id))
        {
            let (body_min, body_max) = body.world_bounds();
            bounds = Some(match bounds {
                Some((min, max)) => (
                    Vec2::new(min.x.min(body_min.x), min.y.min(body_min.y)),
                    Vec2::new(max.x.max(body_max.x), max.y.max(body_max.y)),
                ),
                None => (body_min, body_max),
            });
        }
        bounds
    }

    pub fn translate_bodies(&mut self, selected: &[ObjectId], delta: Vec2) {
        for body in self
            .bodies
            .iter_mut()
            .filter(|body| selected.contains(&body.id))
        {
            body.position += delta;
        }
    }

    pub fn freeze_bodies(&mut self, selected: &[ObjectId]) {
        for body in self
            .bodies
            .iter_mut()
            .filter(|body| selected.contains(&body.id))
        {
            body.linear_velocity = Vec2::ZERO;
            body.angular_velocity = 0.0;
        }
    }

    pub fn resize_body(
        &mut self,
        id: ObjectId,
        scale: Vec2,
        fixed_local: Vec2,
    ) -> Result<(), String> {
        if !scale.is_finite() || scale.x <= 0.0 || scale.y <= 0.0 {
            return Err("Resize scale must be positive and finite".into());
        }
        let index = self
            .bodies
            .iter()
            .position(|body| body.id == id)
            .ok_or_else(|| format!("Body {id} does not exist"))?;
        let mut candidate = self.bodies[index].clone();
        candidate.shape = candidate.shape.scaled(scale);
        candidate.position += fixed_local.rotate(candidate.rotation)
            - fixed_local.scaled(scale).rotate(candidate.rotation);
        candidate.validate()?;

        let mut joints = self.joints.clone();
        for joint in &mut joints {
            if joint.body_a == Some(id) {
                joint.anchor_a = joint.anchor_a.scaled(scale);
            }
            if joint.body_b == Some(id) {
                joint.anchor_b = joint.anchor_b.scaled(scale);
            }
            if !joint.anchor_a.is_finite() || !joint.anchor_b.is_finite() {
                return Err(format!("Joint {} has invalid resized anchors", joint.id));
            }
        }
        let mut tracers = self.tracers.clone();
        for tracer in &mut tracers {
            if tracer.body == id {
                tracer.local_anchor = tracer.local_anchor.scaled(scale);
                if !tracer.local_anchor.is_finite() {
                    return Err(format!(
                        "Tracer {} has an invalid resized anchor",
                        tracer.id
                    ));
                }
            }
        }

        self.bodies[index] = candidate;
        self.joints = joints;
        self.tracers = tracers;
        Ok(())
    }

    pub fn duplicate_bodies(&mut self, selected: &[ObjectId], offset: Vec2) -> Vec<ObjectId> {
        let mut next_id = self.next_id();
        let mut id_map = Vec::new();
        let mut bodies = Vec::new();
        for body in &self.bodies {
            if !selected.contains(&body.id) {
                continue;
            }
            let mut clone = body.clone();
            clone.id = next_id;
            clone.position += offset;
            id_map.push((body.id, next_id));
            bodies.push(clone);
            next_id += 1;
        }
        if bodies.is_empty() {
            return Vec::new();
        }

        let new_ids = bodies.iter().map(|body| body.id).collect();
        let remap = |id| {
            id_map
                .iter()
                .find(|(original, _)| *original == id)
                .map(|(_, duplicate)| *duplicate)
        };
        let joints = self
            .joints
            .iter()
            .filter_map(|joint| {
                let (Some(body_a), Some(body_b)) =
                    (joint.body_a.and_then(remap), joint.body_b.and_then(remap))
                else {
                    return None;
                };
                let mut clone = joint.clone();
                clone.id = next_id;
                clone.body_a = Some(body_a);
                clone.body_b = Some(body_b);
                next_id += 1;
                Some(clone)
            })
            .collect::<Vec<_>>();
        let tracers = self
            .tracers
            .iter()
            .filter_map(|tracer| {
                let mut clone = tracer.clone();
                clone.body = remap(tracer.body)?;
                clone.id = next_id;
                next_id += 1;
                Some(clone)
            })
            .collect::<Vec<_>>();

        self.bodies.extend(bodies);
        self.joints.extend(joints);
        self.tracers.extend(tracers);
        new_ids
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.version != SCENE_VERSION {
            return Err(format!(
                "Unsupported scene version {} (expected {SCENE_VERSION})",
                self.version
            ));
        }
        if !self.gravity.is_finite() {
            return Err("Gravity must contain finite values".into());
        }
        if !self.gravitational_constant.is_finite()
            || !(0.0..=1000.0).contains(&self.gravitational_constant)
        {
            return Err("Attraction G must be finite and between 0 and 1000".into());
        }
        if self.camera.is_some_and(|camera| {
            !camera.center.is_finite()
                || !camera.pixels_per_meter.is_finite()
                || camera.pixels_per_meter <= 0.0
        }) {
            return Err("Camera must have a finite center and positive zoom".into());
        }
        if self
            .kill_radius
            .is_some_and(|radius| !radius.is_finite() || radius <= 0.0)
        {
            return Err("Kill radius must be positive and finite".into());
        }
        if !(1..=64).contains(&self.solver_iterations) {
            return Err("Solver iterations must be between 1 and 64".into());
        }
        if !(1..=16).contains(&self.substeps) {
            return Err("Physics substeps must be between 1 and 16".into());
        }
        if !self.length_unit.is_finite() || self.length_unit <= 0.0 {
            return Err("Length unit must be positive and finite".into());
        }
        if !(1..=64).contains(&self.num_internal_pgs_iterations) {
            return Err("Internal PGS iterations must be between 1 and 64".into());
        }
        if !(0..=64).contains(&self.num_internal_stabilization_iterations) {
            return Err("Internal stabilization iterations must be between 0 and 64".into());
        }
        if !(0..=64).contains(&self.max_ccd_substeps) {
            return Err("Maximum CCD substeps must be between 0 and 64".into());
        }
        if !self.normalized_prediction_distance.is_finite()
            || !(0.0..=1.0).contains(&self.normalized_prediction_distance)
        {
            return Err("Normalized prediction distance must be finite and between 0 and 1".into());
        }
        if !self.normalized_allowed_linear_error.is_finite()
            || !(0.0..=0.1).contains(&self.normalized_allowed_linear_error)
        {
            return Err(
                "Normalized allowed linear error must be finite and between 0 and 0.1".into(),
            );
        }
        if !self.fluid_particle_radius.is_finite()
            || !(0.005..=1.0).contains(&self.fluid_particle_radius)
        {
            return Err("Liquid particle radius must be between 0.005 and 1 m".into());
        }
        if !self.fluid_boundary_force_coefficient.is_finite()
            || !(0.0..=1.0).contains(&self.fluid_boundary_force_coefficient)
        {
            return Err("Liquid boundary force coefficient must be between 0 and 1".into());
        }
        if !(1..=80).contains(&self.fluid_min_pressure_iterations)
            || !(1..=80).contains(&self.fluid_max_pressure_iterations)
            || self.fluid_min_pressure_iterations > self.fluid_max_pressure_iterations
        {
            return Err(
                "Liquid pressure iterations must satisfy 1 <= minimum <= maximum <= 80".into(),
            );
        }
        if !(1..=80).contains(&self.fluid_min_divergence_iterations)
            || !(1..=80).contains(&self.fluid_max_divergence_iterations)
            || self.fluid_min_divergence_iterations > self.fluid_max_divergence_iterations
        {
            return Err(
                "Liquid divergence iterations must satisfy 1 <= minimum <= maximum <= 80".into(),
            );
        }
        if !self.fluid_max_density_error.is_finite()
            || !(0.0..=0.5).contains(&self.fluid_max_density_error)
        {
            return Err("Liquid maximum density error must be between 0 and 0.5".into());
        }
        if !self.fluid_max_divergence_error.is_finite()
            || !(0.0..=2.0).contains(&self.fluid_max_divergence_error)
        {
            return Err("Liquid maximum divergence error must be between 0 and 2".into());
        }
        for (index, body) in self.bodies.iter().enumerate() {
            body.validate()?;
            if self.bodies[..index].iter().any(|other| other.id == body.id) {
                return Err(format!("Duplicate object ID {}", body.id));
            }
        }
        for (index, joint) in self.joints.iter().enumerate() {
            if self.bodies.iter().any(|body| body.id == joint.id)
                || self.joints[..index]
                    .iter()
                    .any(|other| other.id == joint.id)
            {
                return Err(format!("Duplicate object ID {}", joint.id));
            }
            if joint.body_a.is_none() && joint.body_b.is_none() {
                return Err(format!("Joint {} is not attached to a body", joint.id));
            }
            if joint.body_a == joint.body_b {
                return Err(format!("Joint {} needs two different endpoints", joint.id));
            }
            for id in [joint.body_a, joint.body_b].into_iter().flatten() {
                if self.body(id).is_none() {
                    return Err(format!("Joint {} references missing object {id}", joint.id));
                }
            }
            if !joint.anchor_a.is_finite() || !joint.anchor_b.is_finite() {
                return Err(format!("Joint {} has invalid anchors", joint.id));
            }
            if joint
                .glue_marker_size
                .is_some_and(|size| !size.is_finite() || size <= 0.0)
            {
                return Err(format!(
                    "Joint {} has an invalid glue marker size",
                    joint.id
                ));
            }
            if joint
                .axle_marker_size
                .is_some_and(|size| !size.is_finite() || size <= 0.0)
            {
                return Err(format!(
                    "Joint {} has an invalid axle marker size",
                    joint.id
                ));
            }
            match joint.kind {
                JointKind::Revolute {
                    motor_speed,
                    motor_torque,
                    ..
                } if !motor_speed.is_finite()
                    || !motor_torque.is_finite()
                    || motor_torque < 0.0 =>
                {
                    return Err(format!("Joint {} has invalid motor values", joint.id));
                }
                JointKind::Spring {
                    rest_length,
                    stiffness,
                    damping,
                } if !rest_length.is_finite()
                    || rest_length < 0.0
                    || !stiffness.is_finite()
                    || stiffness <= 0.0
                    || !damping.is_finite()
                    || damping < 0.0 =>
                {
                    return Err(format!("Joint {} has invalid spring values", joint.id));
                }
                _ => {}
            }
        }
        for (index, tracer) in self.tracers.iter().enumerate() {
            if self.bodies.iter().any(|body| body.id == tracer.id)
                || self.joints.iter().any(|joint| joint.id == tracer.id)
                || self.tracers[..index]
                    .iter()
                    .any(|other| other.id == tracer.id)
            {
                return Err(format!("Duplicate object ID {}", tracer.id));
            }
            if self.body(tracer.body).is_none() {
                return Err(format!(
                    "Tracer {} references missing object {}",
                    tracer.id, tracer.body
                ));
            }
            if !tracer.local_anchor.is_finite() {
                return Err(format!("Tracer {} has an invalid anchor", tracer.id));
            }
            if !tracer.stroke_width.is_finite()
                || !(MIN_TRACER_STROKE_WIDTH..=MAX_TRACER_STROKE_WIDTH)
                    .contains(&tracer.stroke_width)
            {
                return Err(format!("Tracer {} has an invalid stroke width", tracer.id));
            }
            if !tracer.duration.is_finite()
                || !(MIN_TRACER_DURATION..=MAX_TRACER_DURATION).contains(&tracer.duration)
            {
                return Err(format!("Tracer {} has an invalid duration", tracer.id));
            }
        }
        let mut total_fluid_particles = 0_usize;
        for (index, fluid) in self.fluids.iter().enumerate() {
            if self.bodies.iter().any(|body| body.id == fluid.id)
                || self.joints.iter().any(|joint| joint.id == fluid.id)
                || self.tracers.iter().any(|tracer| tracer.id == fluid.id)
                || self.fluids[..index]
                    .iter()
                    .any(|other| other.id == fluid.id)
            {
                return Err(format!("Duplicate object ID {}", fluid.id));
            }
            if !fluid.density.is_finite() || fluid.density <= 0.0 {
                return Err(format!("Liquid {} must have positive density", fluid.id));
            }
            if !fluid.viscosity.is_finite() || !(0.0..=10.0).contains(&fluid.viscosity) {
                return Err(format!("Liquid {} has invalid viscosity", fluid.id));
            }
            if fluid.particles.len() > MAX_FLUID_PARTICLES_PER_REGION {
                return Err(format!(
                    "Liquid {} exceeds {MAX_FLUID_PARTICLES_PER_REGION} particles",
                    fluid.id
                ));
            }
            if fluid
                .particles
                .iter()
                .any(|particle| !particle.position.is_finite() || !particle.velocity.is_finite())
            {
                return Err(format!(
                    "Liquid {} has a non-finite particle position or velocity",
                    fluid.id
                ));
            }
            total_fluid_particles = total_fluid_particles.saturating_add(fluid.particles.len());
            if total_fluid_particles > MAX_FLUID_PARTICLES {
                return Err(format!(
                    "Scene cannot exceed {MAX_FLUID_PARTICLES} liquid particles"
                ));
            }
        }
        Ok(())
    }
}

pub fn signed_area(vertices: &[Vec2]) -> f32 {
    vertices
        .iter()
        .zip(vertices.iter().cycle().skip(1))
        .take(vertices.len())
        .map(|(a, b)| a.cross(*b))
        .sum::<f32>()
        * 0.5
}

pub fn polygon_centroid(vertices: &[Vec2]) -> Option<Vec2> {
    let mut weighted = Vec2::ZERO;
    let mut twice_area = 0.0;
    for (a, b) in vertices
        .iter()
        .zip(vertices.iter().cycle().skip(1))
        .take(vertices.len())
    {
        let cross = a.cross(*b);
        weighted += (*a + *b) * cross;
        twice_area += cross;
    }
    (twice_area.abs() >= f32::EPSILON).then_some(weighted / (3.0 * twice_area))
}

pub fn triangulate_polygon(vertices: &[Vec2]) -> Option<Vec<[u32; 3]>> {
    validate_polygon(vertices).ok()?;
    let winding = signed_area(vertices).signum();
    let mut remaining: Vec<u32> = (0..vertices.len() as u32).collect();
    let mut triangles = Vec::with_capacity(vertices.len() - 2);

    while remaining.len() > 3 {
        let mut ear = None;
        for index in 0..remaining.len() {
            let previous = remaining[(index + remaining.len() - 1) % remaining.len()];
            let current = remaining[index];
            let next = remaining[(index + 1) % remaining.len()];
            let a = vertices[previous as usize];
            let b = vertices[current as usize];
            let c = vertices[next as usize];
            if (b - a).cross(c - b) * winding <= 0.0 {
                continue;
            }
            let contains_vertex = remaining.iter().copied().any(|other| {
                other != previous
                    && other != current
                    && other != next
                    && point_in_triangle(vertices[other as usize], a, b, c)
            });
            if !contains_vertex {
                ear = Some((index, previous, current, next));
                break;
            }
        }
        let (index, previous, current, next) = ear?;
        triangles.push(if winding > 0.0 {
            [previous, current, next]
        } else {
            [next, current, previous]
        });
        remaining.remove(index);
    }

    let [a, b, c] = [remaining[0], remaining[1], remaining[2]];
    triangles.push(if winding > 0.0 { [a, b, c] } else { [c, b, a] });
    Some(triangles)
}

pub fn triangulate_polygon_with_holes(
    polygon: &PolygonWithHoles,
) -> Option<(Vec<Vec2>, Vec<[u32; 3]>)> {
    validate_polygon(&polygon.vertices).ok()?;
    if polygon.holes.is_empty() {
        return triangulate_polygon(&polygon.vertices)
            .map(|triangles| (polygon.vertices.clone(), triangles));
    }
    for hole in &polygon.holes {
        validate_polygon(hole).ok()?;
    }

    use geo::TriangulateEarcut as _;

    let points: Vec<Vec2> = polygon
        .vertices
        .iter()
        .copied()
        .chain(polygon.holes.iter().flatten().copied())
        .collect();
    let coordinates: Vec<geo::Coord<f64>> = points
        .iter()
        .map(|point| geo::Coord {
            x: f64::from(point.x),
            y: f64::from(point.y),
        })
        .collect();
    let exterior = geo::LineString::from(coordinates[..polygon.vertices.len()].to_vec());
    let mut first_hole = polygon.vertices.len();
    let holes = polygon
        .holes
        .iter()
        .map(|hole| {
            let start = first_hole;
            first_hole += hole.len();
            geo::LineString::from(coordinates[start..first_hole].to_vec())
        })
        .collect();
    let triangles = geo::Polygon::new(exterior, holes).earcut_triangles();
    if triangles.is_empty() {
        return None;
    }
    let index = |coordinate: geo::Coord<f64>| {
        coordinates
            .iter()
            .position(|candidate| *candidate == coordinate)
            .map(|index| index as u32)
    };
    let triangles = triangles
        .into_iter()
        .map(|triangle| {
            Some([
                index(triangle.v1())?,
                index(triangle.v2())?,
                index(triangle.v3())?,
            ])
        })
        .collect::<Option<Vec<_>>>()?;
    Some((points, triangles))
}

fn geo_ring(points: impl IntoIterator<Item = Vec2>) -> geo::LineString<f64> {
    let mut ring = geo::LineString::from(
        points
            .into_iter()
            .map(|point| geo::Coord {
                x: f64::from(point.x),
                y: f64::from(point.y),
            })
            .collect::<Vec<_>>(),
    );
    ring.close();
    ring
}

const CARVE_CIRCLE_SEGMENTS: usize = 128;

pub fn bodies_overlap(first: &Body, second: &Body) -> bool {
    use geo::Intersects as _;

    let (first_min, first_max) = first.world_bounds();
    let (second_min, second_max) = second.world_bounds();
    if first_max.x < second_min.x
        || second_max.x < first_min.x
        || first_max.y < second_min.y
        || second_max.y < first_min.y
    {
        return false;
    }
    body_geo(first).intersects(&body_geo(second))
}

fn body_geo(body: &Body) -> geo::MultiPolygon<f64> {
    let polygons = match &body.shape {
        Shape::Circle { radius } => {
            let points = (0..CARVE_CIRCLE_SEGMENTS).map(|index| {
                let angle = index as f32 * std::f32::consts::TAU / CARVE_CIRCLE_SEGMENTS as f32;
                body.position + Vec2::new(angle.cos(), angle.sin()) * *radius
            });
            vec![geo::Polygon::new(geo_ring(points), Vec::new())]
        }
        Shape::Box { half_extents } => {
            let points = [
                Vec2::new(-half_extents.x, -half_extents.y),
                Vec2::new(half_extents.x, -half_extents.y),
                Vec2::new(half_extents.x, half_extents.y),
                Vec2::new(-half_extents.x, half_extents.y),
            ]
            .into_iter()
            .map(|point| body.world_point(point));
            vec![geo::Polygon::new(geo_ring(points), Vec::new())]
        }
        Shape::Polygon { vertices } => vec![geo::Polygon::new(
            geo_ring(vertices.iter().map(|point| body.world_point(*point))),
            Vec::new(),
        )],
        Shape::MultiPolygon { polygons } => polygons
            .iter()
            .map(|polygon| {
                geo::Polygon::new(
                    geo_ring(
                        polygon
                            .vertices
                            .iter()
                            .map(|point| body.world_point(*point)),
                    ),
                    polygon
                        .holes
                        .iter()
                        .map(|hole| geo_ring(hole.iter().map(|point| body.world_point(*point))))
                        .collect(),
                )
            })
            .collect(),
    };
    geo::MultiPolygon(polygons)
}

fn model_ring(coordinates: &[geo::Coord<f64>], body: &Body) -> Vec<Vec2> {
    let mut points: Vec<Vec2> = coordinates
        .iter()
        .map(|point| body.local_point(Vec2::new(point.x as f32, point.y as f32)))
        .collect();
    if points
        .first()
        .zip(points.last())
        .is_some_and(|(first, last)| (*first - *last).length_squared() < 0.000000000001)
    {
        points.pop();
    }
    points.dedup_by(|a, b| (*a - *b).length_squared() < 0.000000000001);
    loop {
        let mut removed = false;
        for index in 0..points.len() {
            let a = points[(index + points.len() - 1) % points.len()];
            let b = points[index];
            let c = points[(index + 1) % points.len()];
            if (b - a).cross(c - b).abs() < 0.000001 {
                points.remove(index);
                removed = true;
                break;
            }
        }
        if !removed || points.len() < 3 {
            break;
        }
    }
    points
}

pub fn carve_shape(target: &Body, cutter: &Body) -> Option<Shape> {
    use geo::{BooleanOps as _, Intersects as _};

    let target_geometry = body_geo(target);
    let cutter_geometry = body_geo(cutter);
    if !target_geometry.intersects(&cutter_geometry) {
        return Some(target.shape.clone());
    }
    let difference = target_geometry.difference(&cutter_geometry);
    let polygons: Vec<PolygonWithHoles> = difference
        .0
        .into_iter()
        .filter_map(|polygon| {
            let (exterior, holes) = polygon.into_inner();
            let region = PolygonWithHoles {
                vertices: model_ring(&exterior.0, target),
                holes: holes
                    .into_iter()
                    .map(|hole| model_ring(&hole.0, target))
                    .filter(|hole| hole.len() >= 3 && signed_area(hole).abs() >= 0.0001)
                    .collect(),
            };
            (region.vertices.len() >= 3 && signed_area(&region.vertices).abs() >= 0.0001)
                .then_some(region)
        })
        .collect();
    match polygons.as_slice() {
        [] => None,
        [polygon] if polygon.holes.is_empty() => Some(Shape::Polygon {
            vertices: polygon.vertices.clone(),
        }),
        _ => Some(Shape::MultiPolygon { polygons }),
    }
}

fn point_in_triangle(point: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let ab = (b - a).cross(point - a);
    let bc = (c - b).cross(point - b);
    let ca = (a - c).cross(point - c);
    (ab >= 0.0 && bc >= 0.0 && ca >= 0.0) || (ab <= 0.0 && bc <= 0.0 && ca <= 0.0)
}

fn point_in_polygon(vertices: &[Vec2], point: Vec2) -> bool {
    let mut inside = false;
    for (a, b) in vertices
        .iter()
        .zip(vertices.iter().cycle().skip(1))
        .take(vertices.len())
    {
        if point_on_segment(point, *a, *b) {
            return true;
        }
        if (a.y > point.y) != (b.y > point.y) {
            let crossing_x = a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if crossing_x > point.x {
                inside = !inside;
            }
        }
    }
    inside
}

fn point_on_segment(point: Vec2, a: Vec2, b: Vec2) -> bool {
    let edge = b - a;
    (b - a).cross(point - a).abs() <= 0.000001
        && (point - a).dot(edge) >= -0.000001
        && (point - b).dot(edge) <= 0.000001
}

fn segments_intersect(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let ab_c = (b - a).cross(c - a);
    let ab_d = (b - a).cross(d - a);
    let cd_a = (d - c).cross(a - c);
    let cd_b = (d - c).cross(b - c);
    let opposite =
        |first: f32, second: f32| (first > 0.0 && second < 0.0) || (first < 0.0 && second > 0.0);
    (opposite(ab_c, ab_d) && opposite(cd_a, cd_b))
        || (ab_c == 0.0 && point_on_segment(c, a, b))
        || (ab_d == 0.0 && point_on_segment(d, a, b))
        || (cd_a == 0.0 && point_on_segment(a, c, d))
        || (cd_b == 0.0 && point_on_segment(b, c, d))
}

pub fn validate_polygon(vertices: &[Vec2]) -> Result<(), String> {
    if vertices.len() < 3 || vertices.len() > 256 {
        return Err("A polygon needs between 3 and 256 vertices".into());
    }
    if vertices.iter().any(|point| !point.is_finite()) {
        return Err("Polygon vertices must be finite".into());
    }
    if signed_area(vertices).abs() < 0.0001 {
        return Err("Polygon area is too small".into());
    }
    for index in 0..vertices.len() {
        let a = vertices[index];
        let b = vertices[(index + 1) % vertices.len()];
        let c = vertices[(index + 2) % vertices.len()];
        if (b - a).length_squared() == 0.0 || (b - a).cross(c - b).abs() < 0.000001 {
            return Err("Polygon has a straight or duplicate edge".into());
        }
    }
    for first in 0..vertices.len() {
        for second in first + 1..vertices.len() {
            if (first + 1) % vertices.len() == second || (second + 1) % vertices.len() == first {
                continue;
            }
            if segments_intersect(
                vertices[first],
                vertices[(first + 1) % vertices.len()],
                vertices[second],
                vertices[(second + 1) % vertices.len()],
            ) {
                return Err("Polygon edges cannot cross or touch".into());
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_vec2_near(actual: Vec2, expected: Vec2) {
        assert!(
            (actual - expected).length() < 0.00001,
            "{actual:?} != {expected:?}"
        );
    }

    #[test]
    fn body_point_transform_round_trip() {
        let mut body = Body::new(1, Shape::Circle { radius: 1.0 }, Vec2::new(3.0, 4.0));
        body.rotation = 0.7;
        let local = Vec2::new(0.4, -0.2);
        let recovered = body.local_point(body.world_point(local));
        assert!((recovered - local).length() < 0.00001);
    }

    #[test]
    fn direct_mass_editing_updates_density_only_for_dynamic_bodies() {
        let mut body = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(1.0, 0.5),
            },
            Vec2::ZERO,
        );
        assert_eq!(body.density, 1000.0);
        body.set_mass(6.0);
        assert!((body.density - 3.0).abs() < 0.00001);
        assert!((body.mass() - 6.0).abs() < 0.00001);
        body.body_type = BodyType::Static;
        body.set_mass(10.0);
        assert_eq!(body.density, 3.0);
        assert_eq!(body.mass(), 0.0);
    }

    #[test]
    fn collision_settings_default_for_legacy_bodies_and_validate() {
        let body = Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        assert_eq!(body.collision_layer, DEFAULT_COLLISION_LAYER);
        assert_eq!(body.collision_mask, DEFAULT_COLLISION_MASK);

        let mut value = serde_json::to_value(&body).unwrap();
        let object = value.as_object_mut().unwrap();
        object.remove("collision_layer");
        object.remove("collision_mask");
        let legacy: Body = serde_json::from_value(value).unwrap();
        assert_eq!(legacy.collision_layer, DEFAULT_COLLISION_LAYER);
        assert_eq!(legacy.collision_mask, DEFAULT_COLLISION_MASK);

        let mut invalid = body;
        invalid.collision_layer = 0;
        assert!(invalid.validate().is_err());
        invalid.collision_layer = COLLISION_LAYER_COUNT + 1;
        assert!(invalid.validate().is_err());
        assert_eq!(collision_layer_mask(0), 0);
        assert_eq!(collision_layer_mask(COLLISION_LAYER_COUNT + 1), 0);
        assert_eq!(collision_layer_mask(1), 1);
        assert_eq!(collision_layer_mask(COLLISION_LAYER_COUNT), 0b1000_0000);
    }

    #[test]
    fn carving_a_disk_from_a_box_edge_creates_a_simple_concave_polygon() {
        let target = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(1.0, 1.0),
            },
            Vec2::ZERO,
        );
        let cutter = Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(0.0, 1.0));
        let shape = carve_shape(&target, &cutter).unwrap();
        let Shape::Polygon { ref vertices } = shape else {
            panic!("edge carving should produce one simple polygon");
        };
        assert!(vertices.len() > 64);
        shape.validate().unwrap();
        assert!(shape.area() < target.shape.area());
        assert!(shape.contains(Vec2::new(-0.8, 0.8)));
        assert!(!shape.contains(Vec2::new(0.0, 0.9)));
        assert!(shape.contains(Vec2::ZERO));
    }

    #[test]
    fn carving_an_interior_disk_preserves_the_hole() {
        let target = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(1.0, 1.0),
            },
            Vec2::ZERO,
        );
        let cutter = Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        let shape = carve_shape(&target, &cutter).unwrap();
        let Shape::MultiPolygon { polygons } = &shape else {
            panic!("interior carving should preserve a hole");
        };
        assert_eq!(polygons.len(), 1);
        assert_eq!(polygons[0].holes.len(), 1);
        shape.validate().unwrap();
        assert!(!shape.contains(Vec2::ZERO));
        assert!(shape.contains(Vec2::new(0.9, 0.9)));
        assert!(triangulate_polygon_with_holes(&polygons[0]).is_some());
        assert!((shape.area() - (4.0 - std::f32::consts::PI * 0.25)).abs() < 0.02);
    }

    #[test]
    fn carving_can_create_disconnected_regions_and_delete_fully_covered_shapes() {
        let target = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(2.0, 1.0),
            },
            Vec2::ZERO,
        );
        let cutter = Body::new(
            2,
            Shape::Box {
                half_extents: Vec2::new(0.25, 2.0),
            },
            Vec2::ZERO,
        );
        let shape = carve_shape(&target, &cutter).unwrap();
        let Shape::MultiPolygon { polygons } = &shape else {
            panic!("split carving should produce disconnected regions");
        };
        assert_eq!(polygons.len(), 2);
        shape.validate().unwrap();
        assert!((shape.area() - 7.0).abs() < 0.0001);
        assert!(!shape.contains(Vec2::ZERO));
        assert!(shape.contains(Vec2::new(-1.0, 0.0)));
        assert!(shape.contains(Vec2::new(1.0, 0.0)));

        let covering_cutter = Body::new(
            3,
            Shape::Box {
                half_extents: Vec2::new(3.0, 2.0),
            },
            Vec2::ZERO,
        );
        assert!(carve_shape(&target, &covering_cutter).is_none());
        let distant_cutter = Body::new(4, Shape::Circle { radius: 0.5 }, Vec2::new(10.0, 0.0));
        assert_eq!(
            carve_shape(&target, &distant_cutter),
            Some(target.shape.clone())
        );
    }

    fn concave_polygon() -> Vec<Vec2> {
        vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(1.0, 1.0),
            Vec2::new(1.0, 2.0),
            Vec2::new(0.0, 2.0),
        ]
    }

    #[test]
    fn concave_polygon_triangulates_in_both_winding_orders() {
        let u_shape = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(3.0, 0.0),
            Vec2::new(3.0, 3.0),
            Vec2::new(2.0, 3.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(1.0, 1.0),
            Vec2::new(1.0, 3.0),
            Vec2::new(0.0, 3.0),
        ];
        for vertices in [concave_polygon(), u_shape] {
            let expected_area = signed_area(&vertices).abs();
            for reverse in [false, true] {
                let mut vertices = vertices.clone();
                if reverse {
                    vertices.reverse();
                }
                validate_polygon(&vertices).unwrap();
                let shape = Shape::Polygon {
                    vertices: vertices.clone(),
                };
                let triangles = triangulate_polygon(&vertices).unwrap();
                assert_eq!(triangles.len(), vertices.len() - 2);
                let mut area = 0.0;
                for [a, b, c] in triangles {
                    let a = vertices[a as usize];
                    let b = vertices[b as usize];
                    let c = vertices[c as usize];
                    area += (b - a).cross(c - a) * 0.5;
                    assert!(shape.contains((a + b + c) / 3.0));
                }
                assert!((area - expected_area).abs() < 0.00001);
            }
        }
    }

    #[test]
    fn concave_hit_testing_excludes_the_notch() {
        let shape = Shape::Polygon {
            vertices: concave_polygon(),
        };
        assert!(shape.contains(Vec2::new(0.5, 1.5)));
        assert!(shape.contains(Vec2::new(1.5, 0.5)));
        assert!(!shape.contains(Vec2::new(1.5, 1.5)));
        assert!(shape.contains(Vec2::new(1.0, 1.5)));
    }

    #[test]
    fn concave_centroid_is_area_weighted() {
        let center = polygon_centroid(&concave_polygon()).unwrap();
        assert!((center.x - 5.0 / 6.0).abs() < 0.00001);
        assert!((center.y - 5.0 / 6.0).abs() < 0.00001);
    }

    #[test]
    fn rejects_self_intersecting_and_degenerate_polygons() {
        let self_intersecting = [
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 2.0),
            Vec2::new(0.0, 2.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(3.0, -1.0),
        ];
        assert!(validate_polygon(&self_intersecting).is_err());
        assert!(triangulate_polygon(&self_intersecting).is_none());

        let straight_edge = [
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(0.0, 1.0),
        ];
        assert!(validate_polygon(&straight_edge).is_err());
    }

    #[test]
    fn accepts_convex_polygon() {
        let vertices = vec![
            Vec2::new(-1.0, -1.0),
            Vec2::new(1.0, -1.0),
            Vec2::new(1.0, 1.0),
            Vec2::new(-1.0, 1.0),
        ];
        assert!(validate_polygon(&vertices).is_ok());
    }

    #[test]
    fn centimeter_shapes_are_supported() {
        Shape::Circle { radius: 0.005 }.validate().unwrap();
        Shape::Box {
            half_extents: Vec2::new(0.005, 0.005),
        }
        .validate()
        .unwrap();
        validate_polygon(&[
            Vec2::new(-0.005, -0.005),
            Vec2::new(0.005, -0.005),
            Vec2::new(0.005, 0.005),
            Vec2::new(-0.005, 0.005),
        ])
        .unwrap();
    }

    #[test]
    fn hit_test_reveals_the_body_underneath() {
        let mut scene = Scene::default();
        for id in [1, 2] {
            scene.bodies.push(Body::new(
                id,
                Shape::Box {
                    half_extents: Vec2::new(1.0, 1.0),
                },
                Vec2::ZERO,
            ));
        }
        assert_eq!(scene.hit_test(Vec2::ZERO), Some(2));
        assert_eq!(scene.hit_test_excluding(Vec2::ZERO, 2), Some(1));
        assert_eq!(scene.hit_test_excluding(Vec2::ZERO, 1), Some(2));
    }

    #[test]
    fn group_translation_preserves_relative_positions_and_other_bodies() {
        let mut scene = Scene::default();
        for (id, position) in [
            (1, Vec2::new(0.0, 1.0)),
            (2, Vec2::new(2.0, -1.0)),
            (3, Vec2::new(5.0, 2.0)),
        ] {
            scene
                .bodies
                .push(Body::new(id, Shape::Circle { radius: 0.5 }, position));
        }
        scene.translate_bodies(&[1, 2], Vec2::new(0.5, 0.25));
        assert_eq!(scene.body(1).unwrap().position, Vec2::new(0.5, 1.25));
        assert_eq!(scene.body(2).unwrap().position, Vec2::new(2.5, -0.75));
        assert_eq!(scene.body(3).unwrap().position, Vec2::new(5.0, 2.0));
        let spacing = scene.body(2).unwrap().position - scene.body(1).unwrap().position;
        assert_eq!(spacing, Vec2::new(2.0, -2.0));
        scene.translate_bodies(&[1, 2], Vec2::new(-0.25, 0.75));
        assert_eq!(scene.body(1).unwrap().position, Vec2::new(0.25, 2.0));
        assert_eq!(scene.body(2).unwrap().position, Vec2::new(2.25, 0.0));
        assert_eq!(scene.body(3).unwrap().position, Vec2::new(5.0, 2.0));
    }

    #[test]
    fn freeze_bodies_clears_only_selected_velocities() {
        let mut scene = Scene::default();
        for (id, position) in [
            (1, Vec2::new(0.0, 1.0)),
            (2, Vec2::new(2.0, -1.0)),
            (3, Vec2::new(5.0, 2.0)),
        ] {
            let mut body = Body::new(id, Shape::Circle { radius: 0.5 }, position);
            body.linear_velocity = Vec2::new(1.0, 2.0);
            body.angular_velocity = 3.0;
            scene.bodies.push(body);
        }
        scene.freeze_bodies(&[1, 2]);
        for id in [1, 2] {
            assert_eq!(scene.body(id).unwrap().linear_velocity, Vec2::ZERO);
            assert_eq!(scene.body(id).unwrap().angular_velocity, 0.0);
        }
        assert_eq!(scene.body(3).unwrap().linear_velocity, Vec2::new(1.0, 2.0));
        assert_eq!(scene.body(3).unwrap().angular_velocity, 3.0);
    }

    #[test]
    fn body_z_reordering_moves_one_step_and_stops_at_edges() {
        let mut scene = Scene::default();
        for id in 1..=3 {
            scene
                .bodies
                .push(Body::new(id, Shape::Circle { radius: 1.0 }, Vec2::ZERO));
        }
        assert!(!scene.move_body_backward(1));
        assert!(!scene.move_body_forward(3));
        assert!(scene.move_body_forward(1));
        assert_eq!(
            scene.bodies.iter().map(|body| body.id).collect::<Vec<_>>(),
            [2, 1, 3]
        );
        assert_eq!(scene.hit_test(Vec2::ZERO), Some(3));
        assert!(scene.move_body_forward(1));
        assert_eq!(
            scene.bodies.iter().map(|body| body.id).collect::<Vec<_>>(),
            [2, 3, 1]
        );
        assert_eq!(scene.hit_test(Vec2::ZERO), Some(1));
        assert!(scene.move_body_backward(1));
        assert_eq!(
            scene.bodies.iter().map(|body| body.id).collect::<Vec<_>>(),
            [2, 1, 3]
        );
        assert!(scene.move_body_backward(1));
        assert_eq!(
            scene.bodies.iter().map(|body| body.id).collect::<Vec<_>>(),
            [1, 2, 3]
        );
    }

    #[test]
    fn z_reordering_skips_nonoverlapping_bodies() {
        let a = Body::new(1, Shape::Circle { radius: 1.0 }, Vec2::ZERO);
        let b = Body::new(2, Shape::Circle { radius: 1.0 }, Vec2::new(10.0, 0.0));
        let c = Body::new(3, Shape::Circle { radius: 1.0 }, Vec2::new(0.25, 0.0));
        let mut scene = Scene {
            bodies: vec![a, b, c],
            ..Scene::default()
        };
        let original = scene.clone();
        assert!(!scene.can_move_body_backward(1));
        assert!(scene.move_body_forward(1));
        assert_eq!(
            scene.bodies.iter().map(|body| body.id).collect::<Vec<_>>(),
            [2, 3, 1]
        );
        scene = original;
        assert!(scene.move_body_backward(3));
        assert_eq!(
            scene.bodies.iter().map(|body| body.id).collect::<Vec<_>>(),
            [3, 1, 2]
        );
        assert!(!scene.can_move_body_forward(2));
        assert!(!scene.can_move_body_backward(2));
    }

    #[test]
    fn selection_bounds_include_rotation_and_group_extent() {
        let mut scene = Scene::default();
        scene
            .bodies
            .push(Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO));
        let mut rotated_box = Body::new(
            2,
            Shape::Box {
                half_extents: Vec2::new(1.0, 0.5),
            },
            Vec2::new(3.0, 0.0),
        );
        rotated_box.rotation = std::f32::consts::FRAC_PI_2;
        scene.bodies.push(rotated_box);

        let (min, max) = scene.selection_bounds(&[1, 2]).unwrap();
        assert!((min.x + 0.5).abs() < 0.0001);
        assert!((max.x - 3.5).abs() < 0.0001);
        assert!((min.y + 1.0).abs() < 0.0001);
        assert!((max.y - 1.0).abs() < 0.0001);
        assert!((max.x - min.x - 4.0).abs() < 0.0001);
        let (box_min, box_max) = scene.selection_bounds(&[2]).unwrap();
        assert!((box_min.x - 2.5).abs() < 0.0001);
        assert!((box_max.x - 3.5).abs() < 0.0001);
        assert!(scene.selection_bounds(&[]).is_none());
        assert!(scene.selection_bounds(&[99]).is_none());
    }

    #[test]
    fn duplicate_bodies_preserves_attributes_and_uses_scene_order() {
        let mut scene = Scene::default();
        let mut first = Body::new(
            2,
            Shape::Polygon {
                vertices: vec![
                    Vec2::new(-1.0, -0.5),
                    Vec2::new(1.0, -0.5),
                    Vec2::new(0.5, 1.0),
                    Vec2::new(-0.75, 0.75),
                ],
            },
            Vec2::new(2.0, 3.0),
        );
        first.name = "Named assembly part".into();
        first.body_type = BodyType::Static;
        first.rotation = 0.73;
        first.linear_velocity = Vec2::new(4.0, -5.0);
        first.angular_velocity = -1.25;
        first.density = 2.5;
        first.friction = 0.85;
        first.restitution = 0.65;
        first.color = [12, 34, 56, 78];
        first.ccd = true;
        first.collision_layer = 4;
        first.collision_mask = 0b0101_1010;
        let external = Body::new(7, Shape::Circle { radius: 0.75 }, Vec2::new(8.0, 9.0));
        let mut second = Body::new(
            4,
            Shape::Box {
                half_extents: Vec2::new(0.25, 1.5),
            },
            Vec2::new(-3.0, 6.0),
        );
        second.name = "Second custom name".into();
        second.rotation = -0.4;
        second.linear_velocity = Vec2::new(-2.0, 7.0);
        second.angular_velocity = 3.5;
        second.color = [90, 80, 70, 60];
        scene.bodies = vec![first.clone(), external, second.clone()];
        scene.tracers.push(Tracer {
            id: 40,
            body: 7,
            local_anchor: Vec2::new(0.1, 0.2),
            color: [1, 2, 3, 4],
            stroke_width: 2.0,
            duration: 3.0,
        });
        let original = scene.clone();
        let offset = Vec2::new(10.0, -20.0);

        let new_ids = scene.duplicate_bodies(&[4, 999, 2, 4], offset);

        assert_eq!(new_ids, vec![41, 42]);
        assert_eq!(scene.bodies.len(), 5);
        assert_eq!(scene.bodies[..3], original.bodies);
        assert_eq!(scene.tracers, original.tracers);
        for (mut expected, id) in [first, second].into_iter().zip(new_ids) {
            expected.id = id;
            expected.position += offset;
            assert_eq!(scene.body(id), Some(&expected));
        }
        assert_eq!(scene.next_id(), 43);
        scene.validate().unwrap();
    }

    #[test]
    fn duplicate_bodies_remaps_only_internal_joints_and_selected_tracers() {
        let mut scene = Scene {
            bodies: vec![
                Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO),
                Body::new(
                    2,
                    Shape::Box {
                        half_extents: Vec2::new(1.0, 0.5),
                    },
                    Vec2::new(2.0, 0.0),
                ),
                Body::new(3, Shape::Circle { radius: 0.25 }, Vec2::new(4.0, 0.0)),
            ],
            joints: vec![
                Joint {
                    id: 4,
                    body_a: Some(1),
                    body_b: Some(2),
                    anchor_a: Vec2::new(0.2, -0.3),
                    anchor_b: Vec2::new(-0.4, 0.5),
                    kind: JointKind::Fixed,
                    color: [11, 22, 33, 44],
                    glue_marker_size: Some(0.075),
                    axle_marker_size: None,
                },
                Joint {
                    id: 5,
                    body_a: Some(1),
                    body_b: Some(3),
                    anchor_a: Vec2::new(0.6, 0.7),
                    anchor_b: Vec2::new(0.8, 0.9),
                    kind: JointKind::Revolute {
                        motor_enabled: true,
                        motor_speed: 2.5,
                        motor_torque: 8.0,
                    },
                    color: [55, 66, 77, 88],
                    glue_marker_size: None,
                    axle_marker_size: None,
                },
                Joint {
                    id: 6,
                    body_a: Some(2),
                    body_b: None,
                    anchor_a: Vec2::new(-0.1, 0.2),
                    anchor_b: Vec2::new(0.3, -0.4),
                    kind: JointKind::Spring {
                        rest_length: 1.2,
                        stiffness: 30.0,
                        damping: 4.0,
                    },
                    color: [99, 111, 122, 133],
                    glue_marker_size: None,
                    axle_marker_size: None,
                },
            ],
            tracers: vec![
                Tracer {
                    id: 10,
                    body: 1,
                    local_anchor: Vec2::new(0.15, -0.25),
                    color: [101, 102, 103, 104],
                    stroke_width: 3.5,
                    duration: 15.0,
                },
                Tracer {
                    id: 11,
                    body: 3,
                    local_anchor: Vec2::new(0.35, 0.45),
                    color: [105, 106, 107, 108],
                    stroke_width: 4.5,
                    duration: 25.0,
                },
                Tracer {
                    id: 12,
                    body: 2,
                    local_anchor: Vec2::new(-0.55, 0.65),
                    color: [109, 110, 111, 112],
                    stroke_width: 5.5,
                    duration: 35.0,
                },
            ],
            ..Scene::default()
        };
        let original = scene.clone();

        let new_ids = scene.duplicate_bodies(&[1, 2], Vec2::new(5.0, 6.0));

        assert_eq!(new_ids, vec![13, 14]);
        assert_eq!(scene.bodies[..3], original.bodies);
        assert_eq!(scene.joints[..3], original.joints);
        assert_eq!(scene.tracers[..3], original.tracers);
        assert_eq!(scene.joints.len(), 4);
        assert_eq!(scene.tracers.len(), 5);
        let mut expected_joint = original.joints[0].clone();
        expected_joint.id = 15;
        expected_joint.body_a = Some(13);
        expected_joint.body_b = Some(14);
        assert_eq!(scene.joints[3], expected_joint);
        let mut expected_first_tracer = original.tracers[0].clone();
        expected_first_tracer.id = 16;
        expected_first_tracer.body = 13;
        let mut expected_second_tracer = original.tracers[2].clone();
        expected_second_tracer.id = 17;
        expected_second_tracer.body = 14;
        assert_eq!(scene.tracers[3], expected_first_tracer);
        assert_eq!(scene.tracers[4], expected_second_tracer);
        assert!(scene.joints[3..].iter().all(|joint| {
            new_ids.contains(&joint.body_a.unwrap()) && new_ids.contains(&joint.body_b.unwrap())
        }));
        assert!(
            scene.tracers[3..]
                .iter()
                .all(|tracer| new_ids.contains(&tracer.body))
        );
        scene.validate().unwrap();
    }

    #[test]
    fn duplicate_bodies_ignores_empty_and_invalid_selections() {
        let mut scene = Scene::default();
        scene
            .bodies
            .push(Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO));
        scene.joints.push(Joint {
            id: 2,
            body_a: Some(1),
            body_b: None,
            anchor_a: Vec2::ZERO,
            anchor_b: Vec2::new(0.0, 1.0),
            kind: JointKind::Revolute {
                motor_enabled: false,
                motor_speed: 0.0,
                motor_torque: 0.0,
            },
            color: default_joint_color(),
            glue_marker_size: None,
            axle_marker_size: None,
        });
        scene.tracers.push(Tracer {
            id: 3,
            body: 1,
            local_anchor: Vec2::ZERO,
            color: default_tracer_color(),
            stroke_width: DEFAULT_TRACER_STROKE_WIDTH,
            duration: DEFAULT_TRACER_DURATION,
        });
        let original = scene.clone();

        assert!(scene.duplicate_bodies(&[], Vec2::new(1.0, 2.0)).is_empty());
        assert_eq!(scene, original);
        assert!(
            scene
                .duplicate_bodies(&[99, 100], Vec2::new(1.0, 2.0))
                .is_empty()
        );
        assert_eq!(scene, original);
    }

    #[test]
    fn shape_local_bounds_and_scaling_use_local_axes() {
        let circle = Shape::Circle { radius: 0.75 };
        assert_eq!(
            circle.local_bounds(),
            (Vec2::new(-0.75, -0.75), Vec2::new(0.75, 0.75))
        );
        assert_eq!(
            circle.scaled(Vec2::new(2.0, 2.0)),
            Shape::Circle { radius: 1.5 }
        );

        let rectangle = Shape::Box {
            half_extents: Vec2::new(1.0, 0.5),
        };
        assert_eq!(
            rectangle.local_bounds(),
            (Vec2::new(-1.0, -0.5), Vec2::new(1.0, 0.5))
        );
        assert_eq!(
            rectangle.scaled(Vec2::new(2.0, 3.0)),
            Shape::Box {
                half_extents: Vec2::new(2.0, 1.5)
            }
        );

        let polygon = Shape::Polygon {
            vertices: vec![
                Vec2::new(1.0, -1.0),
                Vec2::new(3.0, -1.0),
                Vec2::new(3.0, 2.0),
                Vec2::new(1.0, 2.0),
            ],
        };
        assert_eq!(
            polygon.local_bounds(),
            (Vec2::new(1.0, -1.0), Vec2::new(3.0, 2.0))
        );
        assert_eq!(
            polygon.scaled(Vec2::new(2.0, 0.5)),
            Shape::Polygon {
                vertices: vec![
                    Vec2::new(2.0, -0.5),
                    Vec2::new(6.0, -0.5),
                    Vec2::new(6.0, 1.0),
                    Vec2::new(2.0, 1.0),
                ]
            }
        );
    }

    #[test]
    fn resize_body_scales_each_axis_around_its_fixed_side_handle() {
        for (scale, fixed_local) in [
            (Vec2::new(2.0, 1.0), Vec2::new(-1.0, 0.5)),
            (Vec2::new(1.0, 3.0), Vec2::new(1.0, -0.5)),
        ] {
            let original = Body::new(
                1,
                Shape::Box {
                    half_extents: Vec2::new(1.0, 0.5),
                },
                Vec2::new(2.0, 3.0),
            );
            let fixed_world = original.world_point(fixed_local);
            let expected_position = original.position + fixed_local - fixed_local.scaled(scale);
            let mut scene = Scene {
                bodies: vec![original.clone()],
                ..Scene::default()
            };

            scene.resize_body(1, scale, fixed_local).unwrap();

            let resized = scene.body(1).unwrap();
            assert_eq!(resized.shape, original.shape.scaled(scale));
            assert_vec2_near(resized.position, expected_position);
            assert_vec2_near(resized.world_point(fixed_local.scaled(scale)), fixed_world);
            assert_eq!(
                resized.shape.local_bounds(),
                (
                    Vec2::new(-1.0, -0.5).scaled(scale),
                    Vec2::new(1.0, 0.5).scaled(scale),
                )
            );
            scene.validate().unwrap();
        }
    }

    #[test]
    fn resize_body_keeps_every_uniform_corner_world_stationary() {
        for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let original = Body::new(
                1,
                Shape::Box {
                    half_extents: Vec2::new(1.0, 0.5),
                },
                Vec2::new(-2.0, 3.0),
            );
            let fixed_local = Vec2::new(x, y * 0.5);
            let fixed_world = original.world_point(fixed_local);
            let scale = Vec2::new(1.75, 1.75);
            let mut scene = Scene {
                bodies: vec![original],
                ..Scene::default()
            };

            scene.resize_body(1, scale, fixed_local).unwrap();

            let resized = scene.body(1).unwrap();
            assert_vec2_near(resized.world_point(fixed_local.scaled(scale)), fixed_world);
            assert_eq!(
                resized.shape,
                Shape::Box {
                    half_extents: Vec2::new(1.75, 0.875)
                }
            );
        }
    }

    #[test]
    fn resize_body_preserves_rotated_off_center_fixed_point_without_recentering() {
        let vertices = vec![
            Vec2::new(1.0, 0.0),
            Vec2::new(3.0, 0.0),
            Vec2::new(3.0, 1.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(2.0, 2.0),
            Vec2::new(1.0, 2.0),
        ];
        let mut original = Body::new(
            1,
            Shape::Polygon {
                vertices: vertices.clone(),
            },
            Vec2::new(-4.0, 5.0),
        );
        original.rotation = 0.73;
        original.linear_velocity = Vec2::new(2.0, -3.0);
        original.angular_velocity = 1.25;
        let scale = Vec2::new(1.4, 0.65);
        let fixed_local = Vec2::new(2.0, 1.5);
        let fixed_world = original.world_point(fixed_local);
        let mut expected = original.clone();
        expected.shape = original.shape.scaled(scale);
        expected.position += fixed_local.rotate(original.rotation)
            - fixed_local.scaled(scale).rotate(original.rotation);
        let mut scene = Scene {
            bodies: vec![original],
            ..Scene::default()
        };

        scene.resize_body(1, scale, fixed_local).unwrap();

        assert_eq!(scene.body(1), Some(&expected));
        assert_vec2_near(
            scene
                .body(1)
                .unwrap()
                .world_point(fixed_local.scaled(scale)),
            fixed_world,
        );
        let Shape::Polygon { vertices: resized } = &scene.body(1).unwrap().shape else {
            panic!("Expected polygon");
        };
        for (actual, original) in resized.iter().zip(vertices) {
            assert_vec2_near(*actual, original.scaled(scale));
        }
        scene.validate().unwrap();
    }

    #[test]
    fn resize_body_scales_only_attached_body_anchors() {
        let first = Body::new(
            1,
            Shape::Box {
                half_extents: Vec2::new(1.0, 0.5),
            },
            Vec2::ZERO,
        );
        let second = Body::new(2, Shape::Circle { radius: 0.5 }, Vec2::new(3.0, 0.0));
        let mut scene = Scene {
            bodies: vec![first, second.clone()],
            joints: vec![
                Joint {
                    id: 3,
                    body_a: Some(1),
                    body_b: Some(2),
                    anchor_a: Vec2::new(0.2, -0.4),
                    anchor_b: Vec2::new(0.7, 0.8),
                    kind: JointKind::Fixed,
                    color: [11, 22, 33, 44],
                    glue_marker_size: Some(0.075),
                    axle_marker_size: Some(0.09),
                },
                Joint {
                    id: 4,
                    body_a: Some(2),
                    body_b: Some(1),
                    anchor_a: Vec2::new(-0.3, 0.6),
                    anchor_b: Vec2::new(-0.5, 0.25),
                    kind: JointKind::Spring {
                        rest_length: 1.25,
                        stiffness: 30.0,
                        damping: 4.0,
                    },
                    color: [55, 66, 77, 88],
                    glue_marker_size: None,
                    axle_marker_size: None,
                },
            ],
            tracers: vec![
                Tracer {
                    id: 5,
                    body: 1,
                    local_anchor: Vec2::new(0.3, -0.2),
                    color: [1, 2, 3, 4],
                    stroke_width: 3.0,
                    duration: 15.0,
                },
                Tracer {
                    id: 6,
                    body: 2,
                    local_anchor: Vec2::new(-0.35, 0.45),
                    color: [5, 6, 7, 8],
                    stroke_width: 4.0,
                    duration: 25.0,
                },
            ],
            ..Scene::default()
        };
        let scale = Vec2::new(2.0, 0.5);
        let mut expected_joints = scene.joints.clone();
        expected_joints[0].anchor_a = expected_joints[0].anchor_a.scaled(scale);
        expected_joints[1].anchor_b = expected_joints[1].anchor_b.scaled(scale);
        let mut expected_tracers = scene.tracers.clone();
        expected_tracers[0].local_anchor = expected_tracers[0].local_anchor.scaled(scale);

        scene.resize_body(1, scale, Vec2::ZERO).unwrap();

        assert_eq!(scene.body(2), Some(&second));
        assert_eq!(scene.joints, expected_joints);
        assert_eq!(scene.tracers, expected_tracers);
        scene.validate().unwrap();
    }

    #[test]
    fn resize_body_preserves_background_anchors_and_spring_configuration() {
        let mut scene = Scene {
            bodies: vec![Body::new(
                1,
                Shape::Box {
                    half_extents: Vec2::new(1.0, 0.5),
                },
                Vec2::ZERO,
            )],
            joints: vec![
                Joint {
                    id: 2,
                    body_a: Some(1),
                    body_b: None,
                    anchor_a: Vec2::new(0.25, -0.5),
                    anchor_b: Vec2::new(4.0, -3.0),
                    kind: JointKind::Spring {
                        rest_length: 2.75,
                        stiffness: 18.0,
                        damping: 2.0,
                    },
                    color: [1, 2, 3, 4],
                    glue_marker_size: Some(0.08),
                    axle_marker_size: Some(0.1),
                },
                Joint {
                    id: 3,
                    body_a: None,
                    body_b: Some(1),
                    anchor_a: Vec2::new(-2.0, 5.0),
                    anchor_b: Vec2::new(-0.75, 0.2),
                    kind: JointKind::Revolute {
                        motor_enabled: true,
                        motor_speed: 2.0,
                        motor_torque: 8.0,
                    },
                    color: [5, 6, 7, 8],
                    glue_marker_size: None,
                    axle_marker_size: Some(0.12),
                },
            ],
            ..Scene::default()
        };
        let scale = Vec2::new(1.5, 2.5);
        let mut expected = scene.joints.clone();
        expected[0].anchor_a = expected[0].anchor_a.scaled(scale);
        expected[1].anchor_b = expected[1].anchor_b.scaled(scale);

        scene.resize_body(1, scale, Vec2::ZERO).unwrap();

        assert_eq!(scene.joints, expected);
        assert_eq!(scene.joints[0].anchor_b, Vec2::new(4.0, -3.0));
        assert_eq!(scene.joints[1].anchor_a, Vec2::new(-2.0, 5.0));
        scene.validate().unwrap();
    }

    #[test]
    fn resize_body_rejects_invalid_geometry_without_partial_changes() {
        let mut scene = Scene {
            bodies: vec![Body::new(
                1,
                Shape::Box {
                    half_extents: Vec2::new(0.1, 0.2),
                },
                Vec2::new(2.0, 3.0),
            )],
            joints: vec![Joint {
                id: 2,
                body_a: Some(1),
                body_b: None,
                anchor_a: Vec2::new(0.05, -0.1),
                anchor_b: Vec2::new(3.0, 4.0),
                kind: JointKind::Fixed,
                color: default_joint_color(),
                glue_marker_size: Some(0.08),
                axle_marker_size: None,
            }],
            tracers: vec![Tracer {
                id: 3,
                body: 1,
                local_anchor: Vec2::new(-0.04, 0.08),
                color: default_tracer_color(),
                stroke_width: DEFAULT_TRACER_STROKE_WIDTH,
                duration: DEFAULT_TRACER_DURATION,
            }],
            ..Scene::default()
        };
        scene.validate().unwrap();
        let original = scene.clone();

        for scale in [
            Vec2::ZERO,
            Vec2::new(-1.0, 1.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(f32::NAN, 1.0),
            Vec2::new(f32::INFINITY, 1.0),
            Vec2::new(1.0, f32::NAN),
            Vec2::new(1.0, f32::NEG_INFINITY),
        ] {
            assert!(scene.resize_body(1, scale, Vec2::ZERO).is_err());
            assert_eq!(scene, original);
        }
        assert!(
            scene
                .resize_body(99, Vec2::new(2.0, 2.0), Vec2::ZERO)
                .is_err()
        );
        assert_eq!(scene, original);
        for fixed_local in [Vec2::new(f32::NAN, 0.0), Vec2::new(0.0, f32::INFINITY)] {
            assert!(
                scene
                    .resize_body(1, Vec2::new(2.0, 2.0), fixed_local)
                    .is_err()
            );
            assert_eq!(scene, original);
        }

        assert!(
            scene
                .resize_body(1, Vec2::new(0.01, 1.0), Vec2::ZERO)
                .is_err()
        );
        assert_eq!(scene, original);

        let mut minimum_box = original.clone();
        minimum_box
            .resize_body(1, Vec2::new(0.05, 0.025), Vec2::ZERO)
            .unwrap();
        minimum_box.validate().unwrap();

        let mut circle_scene = original.clone();
        circle_scene.bodies[0].shape = Shape::Circle { radius: 0.01 };
        let original_circle = circle_scene.clone();
        assert!(
            circle_scene
                .resize_body(1, Vec2::new(0.1, 0.1), Vec2::ZERO)
                .is_err()
        );
        assert_eq!(circle_scene, original_circle);
        circle_scene
            .resize_body(1, Vec2::new(0.5, 0.5), Vec2::ZERO)
            .unwrap();
        circle_scene.validate().unwrap();

        let mut polygon_scene = original.clone();
        polygon_scene.bodies[0].shape = Shape::Polygon {
            vertices: vec![
                Vec2::new(-0.01, -0.01),
                Vec2::new(0.01, -0.01),
                Vec2::new(0.01, 0.01),
                Vec2::new(-0.01, 0.01),
            ],
        };
        let original_polygon = polygon_scene.clone();
        assert!(
            polygon_scene
                .resize_body(1, Vec2::new(0.1, 0.1), Vec2::ZERO)
                .is_err()
        );
        assert_eq!(polygon_scene, original_polygon);

        let mut overflowing = original.clone();
        overflowing.joints[0].anchor_a.x = f32::MAX;
        overflowing.tracers[0].local_anchor.x = f32::MAX;
        let original_overflowing = overflowing.clone();
        assert!(
            overflowing
                .resize_body(1, Vec2::new(2.0, 2.0), Vec2::ZERO)
                .is_err()
        );
        assert_eq!(overflowing, original_overflowing);
    }

    #[test]
    fn scene_environment_is_validated_and_backward_compatible() {
        let legacy: Scene = serde_json::from_str(
            r#"{"version":1,"name":"Legacy","gravity":{"x":0.0,"y":-9.81},"bodies":[]}"#,
        )
        .unwrap();
        assert_eq!(legacy.kill_radius, Some(300.0));
        assert_eq!(legacy.camera, None);
        assert_eq!(legacy.solver_iterations, 3);
        assert_eq!(legacy.substeps, 3);
        assert_eq!(legacy.length_unit, 1.0);
        assert_eq!(legacy.num_internal_pgs_iterations, 1);
        assert_eq!(legacy.num_internal_stabilization_iterations, 1);
        assert_eq!(legacy.max_ccd_substeps, 1);
        assert_eq!(legacy.normalized_prediction_distance, 0.0);
        assert_eq!(legacy.normalized_allowed_linear_error, 0.0001);
        assert_eq!(legacy.fluid_min_pressure_iterations, 1);
        assert_eq!(legacy.fluid_max_pressure_iterations, 50);
        assert_eq!(legacy.fluid_max_density_error, 0.05);
        assert_eq!(legacy.fluid_min_divergence_iterations, 1);
        assert_eq!(legacy.fluid_max_divergence_iterations, 50);
        assert_eq!(legacy.fluid_max_divergence_error, 0.1);
        assert_eq!(
            legacy.gravitational_constant,
            DEFAULT_GRAVITATIONAL_CONSTANT
        );
        assert_eq!(legacy.sky_top, [82, 164, 226, 255]);
        assert_eq!(legacy.sky_bottom, [190, 222, 242, 255]);
        assert!(legacy.tracers.is_empty());
        legacy.validate().unwrap();

        let invalid = Scene {
            kill_radius: Some(0.0),
            ..Scene::default()
        };
        assert!(invalid.validate().is_err());
        let invalid_iterations = Scene {
            solver_iterations: 0,
            ..Scene::default()
        };
        assert!(invalid_iterations.validate().is_err());
        let invalid_substeps = Scene {
            substeps: 0,
            ..Scene::default()
        };
        assert!(invalid_substeps.validate().is_err());
        let invalid_length_unit = Scene {
            length_unit: 0.0,
            ..Scene::default()
        };
        assert!(invalid_length_unit.validate().is_err());
        for invalid in [
            Scene {
                num_internal_pgs_iterations: 0,
                ..Scene::default()
            },
            Scene {
                num_internal_pgs_iterations: 65,
                ..Scene::default()
            },
            Scene {
                num_internal_stabilization_iterations: 65,
                ..Scene::default()
            },
            Scene {
                max_ccd_substeps: 65,
                ..Scene::default()
            },
            Scene {
                normalized_prediction_distance: -0.01,
                ..Scene::default()
            },
            Scene {
                normalized_prediction_distance: 1.01,
                ..Scene::default()
            },
            Scene {
                normalized_prediction_distance: f32::NAN,
                ..Scene::default()
            },
            Scene {
                normalized_allowed_linear_error: -0.001,
                ..Scene::default()
            },
            Scene {
                normalized_allowed_linear_error: 0.101,
                ..Scene::default()
            },
            Scene {
                normalized_allowed_linear_error: f32::INFINITY,
                ..Scene::default()
            },
            Scene {
                gravitational_constant: -0.001,
                ..Scene::default()
            },
            Scene {
                gravitational_constant: 1000.1,
                ..Scene::default()
            },
            Scene {
                gravitational_constant: f32::NAN,
                ..Scene::default()
            },
            Scene {
                fluid_min_pressure_iterations: 0,
                ..Scene::default()
            },
            Scene {
                fluid_max_pressure_iterations: 81,
                ..Scene::default()
            },
            Scene {
                fluid_min_pressure_iterations: 20,
                fluid_max_pressure_iterations: 10,
                ..Scene::default()
            },
            Scene {
                fluid_min_divergence_iterations: 0,
                ..Scene::default()
            },
            Scene {
                fluid_max_divergence_iterations: 81,
                ..Scene::default()
            },
            Scene {
                fluid_min_divergence_iterations: 20,
                fluid_max_divergence_iterations: 10,
                ..Scene::default()
            },
            Scene {
                fluid_max_density_error: -0.01,
                ..Scene::default()
            },
            Scene {
                fluid_max_density_error: 0.51,
                ..Scene::default()
            },
            Scene {
                fluid_max_density_error: f32::NAN,
                ..Scene::default()
            },
            Scene {
                fluid_max_divergence_error: -0.01,
                ..Scene::default()
            },
            Scene {
                fluid_max_divergence_error: 2.01,
                ..Scene::default()
            },
            Scene {
                fluid_max_divergence_error: f32::INFINITY,
                ..Scene::default()
            },
        ] {
            assert!(invalid.validate().is_err());
        }
    }

    #[test]
    fn tracer_style_defaults_are_backward_compatible() {
        let tracer: Tracer = serde_json::from_str(r#"{"id":1,"body":2}"#).unwrap();
        assert_eq!(tracer.local_anchor, Vec2::ZERO);
        assert_eq!(tracer.stroke_width, 10.0);
        assert_eq!(tracer.duration, 10.0);
    }

    #[test]
    fn tracer_references_ids_and_style_are_validated() {
        let mut scene = Scene::default();
        scene
            .bodies
            .push(Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO));
        let tracer = Tracer {
            id: 2,
            body: 1,
            local_anchor: Vec2::new(0.25, 0.0),
            color: [200, 100, 50, 180],
            stroke_width: 3.0,
            duration: 20.0,
        };
        scene.tracers.push(tracer.clone());
        scene.validate().unwrap();
        assert_eq!(scene.next_id(), 3);

        for invalid in [
            Tracer {
                id: 1,
                ..tracer.clone()
            },
            Tracer {
                body: 99,
                ..tracer.clone()
            },
            Tracer {
                local_anchor: Vec2::new(f32::NAN, 0.0),
                ..tracer.clone()
            },
            Tracer {
                stroke_width: 0.0,
                ..tracer.clone()
            },
            Tracer {
                duration: f64::INFINITY,
                ..tracer.clone()
            },
        ] {
            scene.tracers[0] = invalid;
            assert!(scene.validate().is_err());
        }
    }

    #[test]
    fn fluid_region_from_rect_builds_a_centered_particle_grid() {
        let region =
            FluidRegion::from_rect_with_radius(7, Vec2::new(-1.0, 2.0), Vec2::new(-0.5, 2.4), 0.08)
                .unwrap();
        assert_eq!(region.id, 7);
        assert_eq!(region.name, "Liquid");
        assert_eq!(region.density, 1000.0);
        assert_eq!(region.viscosity, DEFAULT_FLUID_VISCOSITY);
        assert_eq!(region.color, [60, 140, 240, 220]);
        assert_eq!(region.particles.len(), 6);
        let expected = [
            Vec2::new(-0.91, 2.12),
            Vec2::new(-0.75, 2.12),
            Vec2::new(-0.59, 2.12),
            Vec2::new(-0.91, 2.28),
            Vec2::new(-0.75, 2.28),
            Vec2::new(-0.59, 2.28),
        ];
        for (particle, expected_position) in region.particles.iter().zip(expected) {
            assert_vec2_near(particle.position, expected_position);
            assert_eq!(particle.velocity, Vec2::ZERO);
        }
        let fine =
            FluidRegion::from_rect_with_radius(8, Vec2::ZERO, Vec2::new(0.08, 0.08), 0.04).unwrap();
        assert_eq!(fine.particles.len(), 1);
        assert_vec2_near(fine.particles[0].position, Vec2::new(0.04, 0.04));
        assert!(
            FluidRegion::from_rect_with_radius(9, Vec2::ZERO, Vec2::new(1.0, 1.0), 0.0).is_err()
        );
    }

    #[test]
    fn fluid_region_from_rect_rejects_invalid_bounds_and_particle_overflow() {
        let diameter = 2.0 * FLUID_PARTICLE_RADIUS;
        let single = FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(diameter, diameter)).unwrap();
        assert_eq!(single.particles.len(), 1);
        assert_vec2_near(
            single.particles[0].position,
            Vec2::new(FLUID_PARTICLE_RADIUS, FLUID_PARTICLE_RADIUS),
        );

        for (min, max) in [
            (Vec2::new(f32::NAN, 0.0), Vec2::new(1.0, 1.0)),
            (Vec2::ZERO, Vec2::new(1.0, f32::INFINITY)),
            (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            (Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0)),
            (Vec2::ZERO, Vec2::new(diameter * 0.5, 1.0)),
            (Vec2::ZERO, Vec2::new(1.0, diameter * 0.5)),
            (
                Vec2::new(-f32::MAX, -f32::MAX),
                Vec2::new(f32::MAX, f32::MAX),
            ),
        ] {
            assert!(FluidRegion::from_rect(1, min, max).is_err());
        }
        assert!(FluidRegion::from_rect(1, Vec2::ZERO, Vec2::new(100.0, 100.0)).is_err());
    }

    #[test]
    fn fluid_values_particle_caps_and_ids_are_validated() {
        let mut scene = Scene::default();
        scene
            .bodies
            .push(Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO));
        scene.joints.push(Joint {
            id: 2,
            body_a: Some(1),
            body_b: None,
            anchor_a: Vec2::ZERO,
            anchor_b: Vec2::ZERO,
            kind: JointKind::Fixed,
            color: default_joint_color(),
            glue_marker_size: None,
            axle_marker_size: None,
        });
        scene.tracers.push(Tracer {
            id: 3,
            body: 1,
            local_anchor: Vec2::ZERO,
            color: default_tracer_color(),
            stroke_width: DEFAULT_TRACER_STROKE_WIDTH,
            duration: DEFAULT_TRACER_DURATION,
        });
        let fluid = FluidRegion::from_rect(20, Vec2::ZERO, Vec2::new(1.0, 1.0)).unwrap();
        scene.fluids.push(fluid.clone());
        scene.validate().unwrap();
        assert_eq!(scene.next_id(), 21);

        for invalid in [
            FluidRegion {
                id: 1,
                ..fluid.clone()
            },
            FluidRegion {
                id: 2,
                ..fluid.clone()
            },
            FluidRegion {
                id: 3,
                ..fluid.clone()
            },
            FluidRegion {
                density: 0.0,
                ..fluid.clone()
            },
            FluidRegion {
                density: f32::NAN,
                ..fluid.clone()
            },
            FluidRegion {
                particles: vec![FluidParticle {
                    position: Vec2::new(f32::NAN, 0.0),
                    velocity: Vec2::ZERO,
                }],
                ..fluid.clone()
            },
            FluidRegion {
                particles: vec![FluidParticle {
                    position: Vec2::ZERO,
                    velocity: Vec2::new(0.0, f32::INFINITY),
                }],
                ..fluid.clone()
            },
            FluidRegion {
                particles: vec![
                    FluidParticle {
                        position: Vec2::ZERO,
                        velocity: Vec2::ZERO,
                    };
                    MAX_FLUID_PARTICLES_PER_REGION + 1
                ],
                ..fluid.clone()
            },
        ] {
            scene.fluids[0] = invalid;
            assert!(scene.validate().is_err());
        }
        scene.fluids[0].viscosity = -1.0;
        assert!(scene.validate().is_err());
        scene.fluids = vec![fluid.clone(), fluid];
        assert!(scene.validate().is_err());
        scene.fluid_boundary_force_coefficient = 1.1;
        assert!(scene.validate().is_err());
    }

    #[test]
    fn scene_fluid_particle_cap_is_validated() {
        let fluid_with_particles = |id, count| FluidRegion {
            id,
            name: "Liquid".into(),
            density: 1000.0,
            viscosity: DEFAULT_FLUID_VISCOSITY,
            color: [60, 140, 240, 220],
            particles: vec![
                FluidParticle {
                    position: Vec2::ZERO,
                    velocity: Vec2::ZERO,
                };
                count
            ],
        };
        let mut scene = Scene {
            fluids: (1..=4)
                .map(|id| fluid_with_particles(id, MAX_FLUID_PARTICLES_PER_REGION))
                .collect(),
            ..Scene::default()
        };
        scene.validate().unwrap();
        scene.fluids.push(fluid_with_particles(5, 1));
        assert!(scene.validate().is_err());
    }

    #[test]
    fn fluid_scenes_default_for_legacy_files_and_round_trip() {
        let legacy: Scene = serde_json::from_str(
            r#"{"version":1,"name":"Legacy","gravity":{"x":0.0,"y":-9.81},"bodies":[]}"#,
        )
        .unwrap();
        assert!(legacy.fluids.is_empty());
        assert_eq!(legacy.fluid_particle_radius, FLUID_PARTICLE_RADIUS);
        assert_eq!(legacy.fluid_boundary_force_coefficient, 1.0);
        legacy.validate().unwrap();

        let mut scene = Scene {
            fluid_particle_radius: 0.12,
            fluid_boundary_force_coefficient: 0.25,
            ..Scene::default()
        };
        let mut fluid = FluidRegion::from_rect(9, Vec2::ZERO, Vec2::new(1.0, 0.5)).unwrap();
        fluid.name = "Pool".into();
        fluid.particles[0].velocity = Vec2::new(1.5, -2.0);
        scene.fluids.push(fluid);
        let json = serde_json::to_string(&scene).unwrap();
        let recovered: Scene = serde_json::from_str(&json).unwrap();
        assert_eq!(recovered, scene);
        recovered.validate().unwrap();
    }
}
