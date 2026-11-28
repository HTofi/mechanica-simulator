use crate::model::{
    BodyType, COLLISION_LAYER_COUNT, FluidRegion, JointKind, MAX_TRACER_DURATION,
    MAX_TRACER_STROKE_WIDTH, MIN_TRACER_DURATION, MIN_TRACER_STROKE_WIDTH, ObjectId, Scene, Vec2,
    collision_layer_mask,
};
use eframe::egui::{Color32, ComboBox, DragValue, Grid, RichText, Ui};

#[derive(Default)]
pub struct InspectorResult {
    pub changed: bool,
    pub delete_joint: Option<ObjectId>,
    pub delete_tracer: Option<ObjectId>,
    pub delete_fluid: Option<ObjectId>,
    pub clear_trace: Option<ObjectId>,
    pub freeze_linear_velocity: Option<ObjectId>,
    pub freeze_angular_velocity: Option<ObjectId>,
    pub plot_body: Option<ObjectId>,
    pub resize_body: Option<(ObjectId, Vec2, Vec2)>,
}

fn edit_fluid(ui: &mut Ui, fluid: &mut FluidRegion, result: &mut InspectorResult) {
    Grid::new(("liquid_properties", fluid.id))
        .num_columns(2)
        .show(ui, |ui| {
            ui.label("Name");
            result.changed |= ui.text_edit_singleline(&mut fluid.name).changed();
            ui.end_row();
            ui.label("Particles");
            ui.label(fluid.particles.len().to_string());
            ui.end_row();
            ui.label("Density");
            result.changed |= ui
                .add(
                    DragValue::new(&mut fluid.density)
                        .speed(10.0)
                        .range(1.0..=20000.0)
                        .suffix(" kg/m²"),
                )
                .changed();
            ui.end_row();
            ui.label("Viscosity");
            result.changed |= ui
                .add(
                    DragValue::new(&mut fluid.viscosity)
                        .speed(0.005)
                        .range(0.0..=2.0),
                )
                .changed();
            ui.end_row();
            ui.label("Color");
            result.changed |= ui
                .color_edit_button_srgba_unmultiplied(&mut fluid.color)
                .changed();
            ui.end_row();
        });
    if ui.button("Remove liquid").clicked() {
        result.delete_fluid = Some(fluid.id);
    }
}

pub fn show(
    ui: &mut Ui,
    scene: &mut Scene,
    selected: &[ObjectId],
    locked: bool,
) -> InspectorResult {
    let mut result = InspectorResult::default();
    ui.heading("Inspector");
    ui.separator();
    let selected_body = if selected.len() == 1 {
        selected.first().copied()
    } else {
        None
    };
    if let Some(body) = selected_body.and_then(|id| scene.body_mut(id)) {
        let [red, green, blue] = body.shape.icon_color();
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(body.shape.icon())
                    .color(Color32::from_rgb(red, green, blue))
                    .strong(),
            );
            ui.label(RichText::new(&body.name).strong());
        });
        ui.scope(|ui| {
            Grid::new("body_properties").num_columns(2).show(ui, |ui| {
                ui.label("Name");
                result.changed |= ui.text_edit_singleline(&mut body.name).changed();
                ui.end_row();
                ui.label("Type");
                ComboBox::from_id_salt("body_type")
                    .selected_text(match body.body_type {
                        BodyType::Dynamic => "Dynamic",
                        BodyType::Static => "Static",
                    })
                    .show_ui(ui, |ui| {
                        result.changed |= ui
                            .selectable_value(&mut body.body_type, BodyType::Dynamic, "Dynamic")
                            .changed();
                        result.changed |= ui
                            .selectable_value(&mut body.body_type, BodyType::Static, "Static")
                            .changed();
                    });
                ui.end_row();
                ui.label("Position X / Y");
                ui.horizontal(|ui| {
                    result.changed |= ui
                        .add_enabled(
                            !locked,
                            DragValue::new(&mut body.position.x)
                                .speed(0.05)
                                .suffix(" m"),
                        )
                        .changed();
                    result.changed |= ui
                        .add_enabled(
                            !locked,
                            DragValue::new(&mut body.position.y)
                                .speed(0.05)
                                .suffix(" m"),
                        )
                        .changed();
                });
                ui.end_row();
                ui.label("Rotation");
                let mut degrees = body.rotation.to_degrees();
                if ui
                    .add_enabled(!locked, DragValue::new(&mut degrees).speed(1.0).suffix("°"))
                    .changed()
                {
                    body.rotation = degrees.to_radians();
                    result.changed = true;
                }
                ui.end_row();
                ui.label("Velocity X / Y");
                ui.horizontal(|ui| {
                    result.changed |= ui
                        .add_enabled(
                            !locked,
                            DragValue::new(&mut body.linear_velocity.x)
                                .speed(0.1)
                                .suffix(" m/s"),
                        )
                        .changed();
                    result.changed |= ui
                        .add_enabled(
                            !locked,
                            DragValue::new(&mut body.linear_velocity.y)
                                .speed(0.1)
                                .suffix(" m/s"),
                        )
                        .changed();
                });
                ui.end_row();
                ui.label("");
                if ui.button("Freeze").clicked() {
                    result.freeze_linear_velocity = Some(body.id);
                }
                ui.end_row();
                ui.label("Angular velocity");
                result.changed |= ui
                    .add_enabled(
                        !locked,
                        DragValue::new(&mut body.angular_velocity)
                            .speed(0.1)
                            .suffix(" rad/s"),
                    )
                    .changed();
                ui.end_row();
                ui.label("");
                if ui.button("Freeze").clicked() {
                    result.freeze_angular_velocity = Some(body.id);
                }
                ui.end_row();
                match &body.shape {
                    crate::model::Shape::Circle { radius } => {
                        let mut new_radius = *radius;
                        ui.label("Radius");
                        if ui
                            .add(
                                DragValue::new(&mut new_radius)
                                    .speed(0.01)
                                    .range(0.005..=10000.0)
                                    .suffix(" m"),
                            )
                            .changed()
                        {
                            result.resize_body = Some((
                                body.id,
                                Vec2::new(new_radius / *radius, new_radius / *radius),
                                Vec2::ZERO,
                            ));
                            result.changed = true;
                        }
                        ui.end_row();
                    }
                    _ => {
                        let (min, max) = body.shape.local_bounds();
                        let mut width = max.x - min.x;
                        let mut height = max.y - min.y;
                        ui.label("Width");
                        if ui
                            .add(
                                DragValue::new(&mut width)
                                    .speed(0.01)
                                    .range(0.01..=10000.0)
                                    .suffix(" m"),
                            )
                            .changed()
                        {
                            result.resize_body =
                                Some((body.id, Vec2::new(width / (max.x - min.x), 1.0), Vec2::ZERO));
                            result.changed = true;
                        }
                        ui.end_row();
                        ui.label("Height");
                        if ui
                            .add(
                                DragValue::new(&mut height)
                                    .speed(0.01)
                                    .range(0.01..=10000.0)
                                    .suffix(" m"),
                            )
                            .changed()
                        {
                            result.resize_body =
                                Some((body.id, Vec2::new(1.0, height / (max.y - min.y)), Vec2::ZERO));
                            result.changed = true;
                        }
                        ui.end_row();
                    }
                }
                ui.label("Mass");
                let mut mass = body.mass();
                if ui
                    .add_enabled(
                        body.body_type == BodyType::Dynamic,
                        DragValue::new(&mut mass)
                            .speed(0.1)
                            .range(0.01..=10000.0)
                            .suffix(" kg"),
                    )
                    .on_hover_text("Edit dynamic-body mass; updates density to match")
                    .changed()
                {
                    body.set_mass(mass);
                    result.changed = true;
                }
                ui.end_row();
                ui.label("Density");
                result.changed |= ui
                    .add(
                        DragValue::new(&mut body.density)
                            .speed(10.0)
                            .range(10.0..=100000.0)
                            .suffix(" kg/m²"),
                    )
                    .changed();
                ui.end_row();
                ui.label("Friction");
                result.changed |= ui
                    .add(
                        DragValue::new(&mut body.friction)
                            .speed(0.02)
                            .range(0.0..=2.0),
                    )
                    .changed();
                ui.end_row();
                ui.label("Restitution");
                result.changed |= ui
                    .add(
                        DragValue::new(&mut body.restitution)
                            .speed(0.02)
                            .range(0.0..=1.0),
                    )
                    .changed();
                ui.end_row();
                ui.label("Collision layer");
                ComboBox::from_id_salt("collision_layer")
                    .selected_text(format!("Layer {}", body.collision_layer))
                    .show_ui(ui, |ui| {
                        for layer in 1..=COLLISION_LAYER_COUNT {
                            result.changed |= ui
                                .selectable_value(
                                    &mut body.collision_layer,
                                    layer,
                                    format!("Layer {layer}"),
                                )
                                .changed();
                        }
                    });
                ui.end_row();
                ui.label("Collides with");
                ui.vertical(|ui| {
                    for first_layer in [1, 5] {
                        ui.horizontal(|ui| {
                            for layer in first_layer..=first_layer + 3 {
                                let bit = collision_layer_mask(layer);
                                let mut enabled = body.collision_mask & bit != 0;
                                if ui
                                    .checkbox(&mut enabled, layer.to_string())
                                    .on_hover_text(format!("Layer {layer}"))
                                    .changed()
                                {
                                    body.collision_mask = if enabled {
                                        body.collision_mask | bit
                                    } else {
                                        body.collision_mask & !bit
                                    };
                                    result.changed = true;
                                }
                            }
                        });
                    }
                })
                .response
                .on_hover_text(
                    "Select the layers this body collides with. Both bodies must allow each other's layer. Applies to rigid bodies; liquid interactions are unchanged.",
                );
                ui.end_row();
                ui.label("Color");
                result.changed |= ui
                    .color_edit_button_srgba_unmultiplied(&mut body.color)
                    .changed();
                ui.end_row();
                ui.label("Fast-moving / CCD");
                result.changed |= ui
                    .checkbox(&mut body.ccd, "Prevent tunneling")
                    .on_hover_text(
                        "Also sweep moving/kinematic bodies. Fast bodies already sweep fixed colliders automatically; 0 global CCD substeps disables both.",
                    )
                    .changed();
                ui.end_row();
                ui.label("Attraction");
                result.changed |= ui
                    .checkbox(&mut body.attraction, "Newtonian gravity")
                    .on_hover_text(
                        "Attract other bodies and liquids using G × m₁ × m₂ / r²; dynamic bodies receive equal and opposite forces. Enabling both bodies does not double the pair force.",
                    )
                    .changed();
                ui.end_row();
            });
        });
        ui.add_space(8.0);
        if ui.button("Plot").clicked() {
            result.plot_body = Some(body.id);
        }
        ui.label(format!("Speed: {:.2} m/s", body.linear_velocity.length()));
    } else if let Some(fluid) =
        selected_body.and_then(|id| scene.fluids.iter_mut().find(|fluid| fluid.id == id))
    {
        let [red, green, blue, _] = fluid.color;
        ui.horizontal(|ui| {
            ui.label(
                RichText::new("≈")
                    .color(Color32::from_rgb(red, green, blue))
                    .strong(),
            );
            ui.label(RichText::new(&fluid.name).strong());
        });
        edit_fluid(ui, fluid, &mut result);
    } else if selected.len() <= 1 {
        ui.label("Scene");
        ui.scope(|ui| {
            result.changed |= ui.text_edit_singleline(&mut scene.name).changed();
            Grid::new("environment").num_columns(2).show(ui, |ui| {
                ui.label("Gravity X");
                result.changed |= ui
                    .add(
                        DragValue::new(&mut scene.gravity.x)
                            .speed(0.1)
                            .suffix(" m/s²"),
                    )
                    .changed();
                ui.end_row();
                ui.label("Gravity Y");
                result.changed |= ui
                    .add(
                        DragValue::new(&mut scene.gravity.y)
                            .speed(0.1)
                            .suffix(" m/s²"),
                    )
                    .changed();
                ui.end_row();
                ui.label("Attraction G");
                result.changed |= ui
                    .add(
                        DragValue::new(&mut scene.gravitational_constant)
                            .speed(0.001)
                            .range(0.0..=1000.0)
                            .max_decimals(4)
                            .suffix(" m³/(kg·s²)"),
                    )
                    .on_hover_text(
                        "Global gravitational constant for attraction-enabled bodies; sandbox-scaled rather than the real-world value",
                    )
                    .changed();
                ui.end_row();
                ui.label("Liquid particle radius");
                result.changed |= ui
                    .add(
                        DragValue::new(&mut scene.fluid_particle_radius)
                            .range(0.02..=0.25)
                            .speed(0.005)
                            .suffix(" m"),
                    )
                    .on_hover_text(
                        "Set Salva particle size and future liquid grid spacing; smaller particles have less mass but cost more",
                    )
                    .changed();
                ui.end_row();
                ui.label("Sky top");
                result.changed |= ui
                    .color_edit_button_srgba_unmultiplied(&mut scene.sky_top)
                    .changed();
                ui.end_row();
                ui.label("Sky bottom");
                result.changed |= ui
                    .color_edit_button_srgba_unmultiplied(&mut scene.sky_bottom)
                    .changed();
                ui.end_row();
            });
        });
        ui.add_space(12.0);
        ui.label("Select an object to edit its properties. Pause to edit position, rotation, or velocity.");
        ui.add_space(8.0);
        ui.label(format!(
            "{} bodies · {} joints · {} tracers",
            scene.bodies.len(),
            scene.joints.len(),
            scene.tracers.len()
        ));
        if !scene.fluids.is_empty() {
            ui.add_space(12.0);
            ui.separator();
            ui.label(RichText::new("Liquid regions").strong());
            for fluid in &mut scene.fluids {
                ui.group(|ui| {
                    edit_fluid(ui, fluid, &mut result);
                });
            }
        }
    }

    if let Some(id) = selected_body {
        let attached: Vec<_> = scene
            .joints
            .iter()
            .filter(|joint| joint.body_a == Some(id) || joint.body_b == Some(id))
            .map(|joint| joint.id)
            .collect();
        if !attached.is_empty() {
            ui.add_space(12.0);
            ui.separator();
            ui.label(RichText::new("Attached constraints").strong());
        }
        for joint_id in attached {
            let Some(joint) = scene.joints.iter_mut().find(|joint| joint.id == joint_id) else {
                continue;
            };
            ui.group(|ui| {
                match &mut joint.kind {
                    JointKind::Revolute {
                        motor_enabled,
                        motor_speed,
                        motor_torque,
                    } => {
                        ui.label(format!("Axle #{joint_id}"));
                        ui.scope(|ui| {
                            result.changed |= ui.checkbox(motor_enabled, "Motor enabled").changed();
                            if *motor_enabled {
                                result.changed |= ui
                                    .add(
                                        DragValue::new(motor_speed)
                                            .speed(0.1)
                                            .prefix("Speed ")
                                            .suffix(" rad/s"),
                                    )
                                    .changed();
                                result.changed |= ui
                                    .add(
                                        DragValue::new(motor_torque)
                                            .speed(50.0)
                                            .range(0.0..=10000.0)
                                            .prefix("Max torque ")
                                            .suffix(" N·m"),
                                    )
                                    .changed();
                            }
                        });
                    }
                    JointKind::Spring {
                        rest_length,
                        stiffness,
                        damping,
                    } => {
                        ui.label(format!("Spring #{joint_id}"));
                        ui.scope(|ui| {
                            result.changed |= ui
                                .add(
                                    DragValue::new(rest_length)
                                        .speed(0.05)
                                        .range(0.0..=1000.0)
                                        .prefix("Rest length ")
                                        .suffix(" m"),
                                )
                                .changed();
                            result.changed |= ui
                                .add(
                                    DragValue::new(stiffness)
                                        .speed(50.0)
                                        .range(0.01..=100000.0)
                                        .prefix("Stiffness ")
                                        .suffix(" N/m"),
                                )
                                .changed();
                            result.changed |= ui
                                .add(
                                    DragValue::new(damping)
                                        .speed(5.0)
                                        .range(0.0..=10000.0)
                                        .prefix("Damping ")
                                        .suffix(" N·s/m"),
                                )
                                .changed();
                            ui.horizontal(|ui| {
                                ui.label("Color");
                                result.changed |= ui
                                    .color_edit_button_srgba_unmultiplied(&mut joint.color)
                                    .changed();
                            });
                        });
                    }
                    JointKind::Fixed => {
                        ui.label(format!("Glue #{joint_id}"));
                        ui.scope(|ui| {
                            ui.horizontal(|ui| {
                                ui.label("Color");
                                result.changed |= ui
                                    .color_edit_button_srgba_unmultiplied(&mut joint.color)
                                    .changed();
                            });
                        });
                    }
                }
                if ui.button("Remove constraint").clicked() {
                    result.delete_joint = Some(joint_id);
                }
            });
        }

        let attached_tracers: Vec<_> = scene
            .tracers
            .iter()
            .filter(|tracer| tracer.body == id)
            .map(|tracer| tracer.id)
            .collect();
        if !attached_tracers.is_empty() {
            ui.add_space(12.0);
            ui.separator();
            ui.label(RichText::new("Attached tracers").strong());
        }
        for tracer_id in attached_tracers {
            let Some(tracer) = scene
                .tracers
                .iter_mut()
                .find(|tracer| tracer.id == tracer_id)
            else {
                continue;
            };
            ui.group(|ui| {
                ui.label(format!("Tracer #{tracer_id}"));
                ui.scope(|ui| {
                    result.changed |= ui
                        .add(
                            DragValue::new(&mut tracer.stroke_width)
                                .speed(0.1)
                                .range(MIN_TRACER_STROKE_WIDTH..=MAX_TRACER_STROKE_WIDTH)
                                .prefix("Stroke width ")
                                .suffix(" px"),
                        )
                        .changed();
                    result.changed |= ui
                        .add(
                            DragValue::new(&mut tracer.duration)
                                .speed(0.1)
                                .range(MIN_TRACER_DURATION..=MAX_TRACER_DURATION)
                                .prefix("Duration ")
                                .suffix(" s"),
                        )
                        .changed();
                    ui.horizontal(|ui| {
                        ui.label("Color");
                        result.changed |= ui
                            .color_edit_button_srgba_unmultiplied(&mut tracer.color)
                            .changed();
                    });
                });
                if ui.button("Clear trace").clicked() {
                    result.clear_trace = Some(tracer_id);
                }
                if ui.button("Remove tracer").clicked() {
                    result.delete_tracer = Some(tracer_id);
                }
            });
        }
    }
    result
}
