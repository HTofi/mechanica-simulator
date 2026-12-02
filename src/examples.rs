use crate::model::{Body, BodyType, FluidRegion, Joint, JointKind, Scene, Shape, Vec2};

pub fn blank() -> Scene {
    let mut scene = Scene::default();
    let mut ground = Body::new(
        scene.next_id(),
        Shape::Box {
            half_extents: Vec2::new(250.0, 250.0),
        },
        Vec2::new(0.0, -250.0),
    );
    ground.name = "Ground".into();
    ground.body_type = BodyType::Static;
    ground.color = [93, 206, 82, 255];
    ground.friction = 0.8;
    scene.bodies.push(ground);
    scene
}

pub fn starter() -> Scene {
    let mut scene = named("Playground");
    add_ground(&mut scene);
    let colors = [
        [83, 156, 214, 255],
        [224, 122, 95, 255],
        [125, 211, 192, 255],
    ];
    for (index, color) in colors.into_iter().enumerate() {
        let mut body = Body::new(
            scene.next_id(),
            Shape::Box {
                half_extents: Vec2::new(0.65, 0.35),
            },
            Vec2::new(-2.0, 0.4 + index as f32 * 0.75),
        );
        body.color = color;
        scene.bodies.push(body);
    }
    let mut ball = Body::new(
        scene.next_id(),
        Shape::Circle { radius: 0.65 },
        Vec2::new(2.0, 3.0),
    );
    ball.color = [240, 190, 80, 255];
    ball.restitution = 0.55;
    scene.bodies.push(ball);
    scene
}

pub fn stack() -> Scene {
    let mut scene = named("Box Stack");
    add_ground(&mut scene);
    for row in 0..7 {
        for column in 0..(7 - row) {
            let mut body = Body::new(
                scene.next_id(),
                Shape::Box {
                    half_extents: Vec2::new(0.42, 0.42),
                },
                Vec2::new(
                    (column as f32 - (6 - row) as f32 / 2.0) * 0.88,
                    0.45 + row as f32 * 0.88,
                ),
            );
            body.color = if row % 2 == 0 {
                [83, 156, 214, 255]
            } else {
                [125, 211, 192, 255]
            };
            scene.bodies.push(body);
        }
    }
    scene
}

pub fn pendulum() -> Scene {
    let mut scene = named("Pendulum");
    let mut rod = Body::new(
        scene.next_id(),
        Shape::Box {
            half_extents: Vec2::new(0.12, 1.0),
        },
        Vec2::new(0.0, 4.0),
    );
    rod.color = [83, 156, 214, 255];
    rod.linear_velocity = Vec2::new(0.8, 0.0);
    rod.angular_velocity = 0.8;
    let rod_id = rod.id;
    scene.bodies.push(rod);
    let mut ball = Body::new(
        scene.next_id(),
        Shape::Circle { radius: 0.45 },
        Vec2::new(0.0, 2.55),
    );
    ball.color = [224, 122, 95, 255];
    ball.friction = 0.1;
    ball.linear_velocity = Vec2::new(1.96, 0.0);
    ball.angular_velocity = 0.8;
    let ball_id = ball.id;
    scene.bodies.push(ball);
    scene.joints.push(Joint {
        id: scene.next_id(),
        body_a: None,
        body_b: Some(rod_id),
        anchor_a: Vec2::new(0.0, 5.0),
        anchor_b: Vec2::new(0.0, 1.0),
        kind: JointKind::Revolute {
            motor_enabled: false,
            motor_speed: 2.0,
            motor_torque: 10.0,
        },
        color: [0, 145, 155, 255],
        glue_marker_size: None,
        axle_marker_size: None,
    });
    scene.joints.push(Joint {
        id: scene.next_id(),
        body_a: Some(rod_id),
        body_b: Some(ball_id),
        anchor_a: Vec2::new(0.0, -1.0),
        anchor_b: Vec2::new(0.0, 0.45),
        kind: JointKind::Fixed,
        color: [200, 170, 255, 255],
        glue_marker_size: None,
        axle_marker_size: None,
    });
    scene
}

pub fn motorized_wheel() -> Scene {
    let mut scene = named("Motorized Wheel");
    add_ground(&mut scene);
    let mut wheel = Body::new(
        scene.next_id(),
        Shape::Circle { radius: 1.0 },
        Vec2::new(0.0, 1.05),
    );
    wheel.color = [240, 190, 80, 255];
    wheel.friction = 0.9;
    let wheel_id = wheel.id;
    scene.bodies.push(wheel);
    scene.joints.push(Joint {
        id: scene.next_id(),
        body_a: None,
        body_b: Some(wheel_id),
        anchor_a: Vec2::new(0.0, 1.05),
        anchor_b: Vec2::ZERO,
        kind: JointKind::Revolute {
            motor_enabled: true,
            motor_speed: 3.0,
            motor_torque: 20.0,
        },
        color: [0, 145, 155, 255],
        glue_marker_size: None,
        axle_marker_size: None,
    });
    scene
}

pub fn spring() -> Scene {
    let mut scene = named("Spring");
    let mut body = Body::new(
        scene.next_id(),
        Shape::Box {
            half_extents: Vec2::new(0.6, 0.35),
        },
        Vec2::new(0.0, 3.0),
    );
    body.color = [125, 211, 192, 255];
    let body_id = body.id;
    scene.bodies.push(body);
    scene.joints.push(Joint {
        id: scene.next_id(),
        body_a: None,
        body_b: Some(body_id),
        anchor_a: Vec2::new(0.0, 6.0),
        anchor_b: Vec2::ZERO,
        kind: JointKind::Spring {
            rest_length: 3.0,
            stiffness: 12.0,
            damping: 0.8,
        },
        color: [0, 145, 155, 255],
        glue_marker_size: None,
        axle_marker_size: None,
    });
    scene
}

pub fn fluid_tank() -> Scene {
    fluid_tank_scene("Liquid Tank", 5.0, 2.4, 2.2, 2)
}

pub fn fluid_stress() -> Scene {
    fluid_tank_scene("Liquid Stress Test", 8.0, 6.0, 5.6, 12)
}

pub fn fluid_ground() -> Scene {
    let mut scene = blank();
    scene.name = "Liquid Ground".into();
    scene.solver_iterations = 8;
    scene.substeps = 8;
    scene.fluid_particle_radius = 0.08;
    let mut fluid = FluidRegion::from_rect_with_radius(
        scene.next_id(),
        Vec2::new(-2.0, 0.5),
        Vec2::new(2.0, 2.5),
        scene.fluid_particle_radius,
    )
    .unwrap();
    fluid.name = "Water".into();
    scene.fluids.push(fluid);
    scene
}

pub(crate) fn fluid_tank_scene(
    name: &str,
    width: f32,
    wall_height: f32,
    fluid_top: f32,
    dynamic_count: usize,
) -> Scene {
    let mut scene = named(name);
    scene.solver_iterations = 8;
    scene.substeps = 8;
    scene.fluid_particle_radius = 0.08;
    let mut bottom = Body::new(
        scene.next_id(),
        Shape::Box {
            half_extents: Vec2::new(width * 0.5, 0.15),
        },
        Vec2::new(0.0, 0.15),
    );
    bottom.name = "Tank bottom".into();
    bottom.body_type = BodyType::Static;
    bottom.color = [93, 206, 82, 255];
    scene.bodies.push(bottom);
    for side in [-1.0, 1.0] {
        let mut wall = Body::new(
            scene.next_id(),
            Shape::Box {
                half_extents: Vec2::new(0.15, wall_height * 0.5),
            },
            Vec2::new(side * (width * 0.5 - 0.15), 0.3 + wall_height * 0.5),
        );
        wall.name = "Tank wall".into();
        wall.body_type = BodyType::Static;
        wall.color = [93, 206, 82, 255];
        scene.bodies.push(wall);
    }
    for index in 0..dynamic_count {
        let x = (index as f32 - (dynamic_count - 1) as f32 * 0.5) * 0.55;
        let mut body = Body::new(
            scene.next_id(),
            if index % 2 == 0 {
                Shape::Box {
                    half_extents: Vec2::new(0.22, 0.22),
                }
            } else {
                Shape::Circle { radius: 0.24 }
            },
            Vec2::new(x, fluid_top + 0.5 + (index % 2) as f32 * 0.3),
        );
        body.color = if index % 2 == 0 {
            [224, 122, 95, 255]
        } else {
            [240, 190, 80, 255]
        };
        scene.bodies.push(body);
    }
    let mut fluid = FluidRegion::from_rect_with_radius(
        scene.next_id(),
        Vec2::new(-width * 0.5 + 0.4, 0.5),
        Vec2::new(width * 0.5 - 0.4, fluid_top),
        scene.fluid_particle_radius,
    )
    .unwrap();
    fluid.name = "Water".into();
    scene.fluids.push(fluid);
    scene
}

pub fn stress() -> Scene {
    let mut scene = named("Stress Test — 500 Bodies");
    scene.solver_iterations = 4;
    scene.substeps = 1;
    scene.length_unit = 1.0;
    scene.num_internal_pgs_iterations = 1;
    scene.num_internal_stabilization_iterations = 1;
    scene.max_ccd_substeps = 1;
    scene.normalized_prediction_distance = 0.02;
    scene.normalized_allowed_linear_error = 0.005;
    add_ground(&mut scene);
    for row in 0..25 {
        for column in 0..20 {
            let mut body = Body::new(
                scene.next_id(),
                Shape::Circle { radius: 0.18 },
                Vec2::new((column - 10) as f32 * 0.43, 0.3 + row as f32 * 0.43),
            );
            body.color = if (row + column) % 3 == 0 {
                [224, 122, 95, 255]
            } else {
                [83, 156, 214, 255]
            };
            scene.bodies.push(body);
        }
    }
    scene
}

fn named(name: &str) -> Scene {
    Scene {
        name: name.into(),
        ..Scene::default()
    }
}

fn add_ground(scene: &mut Scene) {
    let mut ground = Body::new(
        scene.next_id(),
        Shape::Box {
            half_extents: Vec2::new(250.0, 250.0),
        },
        Vec2::new(0.0, -250.0),
    );
    ground.name = "Ground".into();
    ground.body_type = BodyType::Static;
    ground.color = [93, 206, 82, 255];
    ground.friction = 0.8;
    scene.bodies.push(ground);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_examples_are_valid() {
        for scene in [
            blank(),
            starter(),
            stack(),
            pendulum(),
            motorized_wheel(),
            spring(),
            fluid_tank(),
            fluid_ground(),
            fluid_stress(),
            stress(),
        ] {
            scene.validate().unwrap();
        }
        for scene in [blank(), starter(), stack(), motorized_wheel(), stress()] {
            let ground = &scene.bodies[0];
            assert_eq!(ground.body_type, BodyType::Static);
            assert_eq!(ground.color, [93, 206, 82, 255]);
            assert_eq!(ground.position, Vec2::new(0.0, -250.0));
            assert!(matches!(
                ground.shape,
                Shape::Box { half_extents } if half_extents == Vec2::new(250.0, 250.0)
            ));
        }
        let scene = pendulum();
        assert_eq!(scene.bodies[0].angular_velocity, 0.8);
        assert_eq!(scene.bodies[1].linear_velocity, Vec2::new(1.96, 0.0));
        for joint in &scene.joints {
            let world_a = joint
                .body_a
                .and_then(|id| scene.body(id))
                .map_or(joint.anchor_a, |body| body.world_point(joint.anchor_a));
            let world_b = joint
                .body_b
                .and_then(|id| scene.body(id))
                .map_or(joint.anchor_b, |body| body.world_point(joint.anchor_b));
            assert!(world_a.distance(world_b) < 0.00001);
        }
    }
}
