use crate::model::{ObjectId, Scene, Vec2};
use crate::plotting::{MEMORY_WARNING_THRESHOLD, PlotSession, Quantity, save_csv};
use eframe::egui::{self, Color32, ComboBox, DragValue, Rect, RichText, Sense, Stroke, Ui, pos2};
use std::collections::HashMap;

#[derive(Clone, Copy)]
enum Component {
    Scalar,
    X,
    Y,
    Magnitude,
    Translational,
    Rotational,
}

impl Component {
    fn label(self) -> &'static str {
        match self {
            Self::Scalar => "Value",
            Self::X => "X",
            Self::Y => "Y",
            Self::Magnitude => "Magnitude",
            Self::Translational => "Translational",
            Self::Rotational => "Rotational",
        }
    }

    fn color(self) -> Color32 {
        match self {
            Self::Scalar | Self::Magnitude => Color32::from_rgb(240, 190, 80),
            Self::X | Self::Translational => Color32::from_rgb(224, 122, 95),
            Self::Y | Self::Rotational => Color32::from_rgb(90, 210, 255),
        }
    }
}

pub fn show(
    context: &egui::Context,
    scene: &Scene,
    plots: &mut HashMap<ObjectId, PlotSession>,
    time: f64,
) -> Option<String> {
    let total_samples: usize = plots.values().map(|session| session.samples.len()).sum();
    let mut closed = Vec::new();
    let mut status = None;
    for (id, session) in plots.iter_mut() {
        let Some(body) = scene.body(*id) else {
            closed.push(*id);
            continue;
        };
        let mut open = true;
        let mut save_requested = false;
        egui::Window::new(RichText::new(format!("{} — Plot", body.name)).color(Color32::WHITE))
            .id(egui::Id::unique(("object-plot", *id)))
            .open(&mut open)
            .resizable(true)
            .default_size([620.0, 430.0])
            .show(context, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Quantity");
                    ComboBox::from_id_salt("plot-quantity")
                        .selected_text(session.quantity.label())
                        .show_ui(ui, |ui| {
                            for quantity in Quantity::ALL {
                                ui.selectable_value(
                                    &mut session.quantity,
                                    quantity,
                                    quantity.label(),
                                );
                            }
                        });
                });
                ui.horizontal_wrapped(|ui| {
                    if session.quantity.is_vector() {
                        ui.checkbox(&mut session.show_primary, "X");
                        ui.checkbox(&mut session.show_secondary, "Y");
                    } else if session.quantity == Quantity::KineticEnergy {
                        ui.checkbox(&mut session.show_primary, "Translational");
                        ui.checkbox(&mut session.show_secondary, "Rotational");
                    }
                    if session.quantity.has_magnitude() {
                        ui.checkbox(&mut session.show_magnitude, "Magnitude");
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("Sampling");
                    let response = ui.add(
                        DragValue::new(&mut session.sample_rate)
                            .range(1.0..=120.0)
                            .speed(1.0)
                            .suffix(" points/s"),
                    );
                    if response.changed() {
                        session.set_sample_rate(session.sample_rate, time);
                    }
                    if ui.button("Save CSV").clicked() {
                        save_requested = true;
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("History / CSV");
                    let response = ui.add(
                        DragValue::new(&mut session.history_seconds)
                            .range(1.0..=86400.0)
                            .speed(5.0)
                            .suffix(" s"),
                    );
                    if response.changed() {
                        session.set_history_seconds(session.history_seconds, time);
                    }
                });
                if let (Some(first), Some(last)) = (session.samples.front(), session.samples.back())
                {
                    ui.label(format!(
                        "{} samples · {:.1} s retained",
                        session.samples.len(),
                        last.time - first.time
                    ));
                } else {
                    ui.label("Waiting for samples");
                }
                if total_samples > MEMORY_WARNING_THRESHOLD {
                    ui.label(
                        RichText::new(format!(
                            "Large history: {total_samples} total samples; memory usage may be high"
                        ))
                        .color(Color32::from_rgb(240, 190, 80)),
                    );
                }
                draw_plot(ui, session);
            });
        if save_requested
            && let Some(path) = rfd::FileDialog::new()
                .add_filter("CSV data", &["csv"])
                .set_file_name("object-plot.csv")
                .save_file()
        {
            status = Some(match save_csv(&path, session) {
                Ok(()) => format!("Plot data saved to {}", path.display()),
                Err(error) => error,
            });
        }
        if !open {
            closed.push(*id);
        }
    }
    for id in closed {
        plots.remove(&id);
    }
    status
}

fn selected_components(session: &PlotSession) -> Vec<Component> {
    if session.quantity == Quantity::KineticEnergy {
        let mut components = Vec::new();
        if session.show_primary {
            components.push(Component::Translational);
        }
        if session.show_secondary {
            components.push(Component::Rotational);
        }
        return components;
    }
    if session.quantity.is_vector() {
        let mut components = Vec::new();
        if session.show_primary {
            components.push(Component::X);
        }
        if session.show_secondary {
            components.push(Component::Y);
        }
        if session.quantity.has_magnitude() && session.show_magnitude {
            components.push(Component::Magnitude);
        }
        return components;
    }
    vec![Component::Scalar]
}

fn component_value(
    sample: &crate::plotting::ObjectSample,
    quantity: Quantity,
    component: Component,
) -> Option<f32> {
    match (quantity, component) {
        (Quantity::Position, Component::X) => Some(sample.position.x),
        (Quantity::Position, Component::Y) => Some(sample.position.y),
        (Quantity::Velocity, Component::X) => Some(sample.velocity.x),
        (Quantity::Velocity, Component::Y) => Some(sample.velocity.y),
        (Quantity::Velocity, Component::Magnitude) => Some(sample.velocity.length()),
        (Quantity::Acceleration, Component::X) => sample.acceleration.map(|value| value.x),
        (Quantity::Acceleration, Component::Y) => sample.acceleration.map(|value| value.y),
        (Quantity::Acceleration, Component::Magnitude) => sample.acceleration.map(Vec2::length),
        (Quantity::Rotation, Component::Scalar) => Some(sample.rotation),
        (Quantity::AngularVelocity, Component::Scalar) => Some(sample.angular_velocity),
        (Quantity::AngularAcceleration, Component::Scalar) => sample.angular_acceleration,
        (Quantity::KineticEnergy, Component::Translational) => Some(sample.translational_energy),
        (Quantity::KineticEnergy, Component::Rotational) => Some(sample.rotational_energy),
        _ => None,
    }
}

fn draw_plot(ui: &mut Ui, session: &PlotSession) {
    let plot_height = (ui.available_height() - 30.0).max(180.0);
    let rect = ui
        .allocate_exact_size(
            eframe::egui::vec2(ui.available_width(), plot_height),
            Sense::hover(),
        )
        .0;
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, Color32::from_rgb(25, 29, 34));
    let components = selected_components(session);
    let (Some(first), Some(last)) = (session.samples.front(), session.samples.back()) else {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "Run or step the simulation to collect data",
            egui::FontId::proportional(14.0),
            Color32::from_rgb(135, 145, 156),
        );
        return;
    };
    let mut minimum = f32::INFINITY;
    let mut maximum = f32::NEG_INFINITY;
    for sample in &session.samples {
        for component in &components {
            if let Some(value) = component_value(sample, session.quantity, *component)
                && value.is_finite()
            {
                minimum = minimum.min(value);
                maximum = maximum.max(value);
            }
        }
    }
    if !minimum.is_finite() || !maximum.is_finite() {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "Select at least one available series",
            egui::FontId::proportional(14.0),
            Color32::from_rgb(135, 145, 156),
        );
        return;
    }
    let padding = ((maximum - minimum) * 0.1).max(0.1);
    minimum -= padding;
    maximum += padding;
    let plot = Rect::from_min_max(
        pos2(rect.left() + 64.0, rect.top() + 32.0),
        pos2(rect.right() - 12.0, rect.bottom() - 40.0),
    );
    painter.rect_stroke(
        plot,
        0.0,
        Stroke::new(1.0, Color32::from_rgb(75, 84, 94)),
        egui::StrokeKind::Inside,
    );
    painter.text(
        pos2(rect.center().x, rect.top() + 8.0),
        egui::Align2::CENTER_TOP,
        format!("{} ({})", session.quantity.label(), session.quantity.unit()),
        egui::FontId::proportional(16.0),
        Color32::from_rgb(220, 225, 232),
    );
    let time_start = first.time;
    let time_range = (last.time - first.time).max(f64::from(f32::EPSILON));
    let value_range = maximum - minimum;
    for index in 0..=4 {
        let amount = index as f32 / 4.0;
        let x = plot.left() + amount * plot.width();
        let y = plot.bottom() - amount * plot.height();
        painter.line_segment(
            [pos2(x, plot.top()), pos2(x, plot.bottom())],
            Stroke::new(1.0, Color32::from_rgb(50, 57, 65)),
        );
        painter.line_segment(
            [pos2(plot.left(), y), pos2(plot.right(), y)],
            Stroke::new(1.0, Color32::from_rgb(50, 57, 65)),
        );
        painter.text(
            pos2(x, plot.bottom() + 6.0),
            egui::Align2::CENTER_TOP,
            format!("{:.2}", time_start + f64::from(amount) * time_range),
            egui::FontId::proportional(14.0),
            Color32::from_rgb(160, 170, 180),
        );
        painter.text(
            pos2(plot.left() - 6.0, y),
            egui::Align2::RIGHT_CENTER,
            format!("{:.2}", minimum + amount * value_range),
            egui::FontId::proportional(14.0),
            Color32::from_rgb(160, 170, 180),
        );
    }
    painter.text(
        pos2(plot.center().x, rect.bottom() - 15.0),
        egui::Align2::CENTER_CENTER,
        "Time (s)",
        egui::FontId::proportional(14.0),
        Color32::from_rgb(160, 170, 180),
    );
    for component in &components {
        for pair in session.samples.as_slices().0.windows(2) {
            draw_sample_segment(
                &painter,
                plot,
                session,
                *component,
                pair,
                time_start,
                time_range,
                minimum,
                value_range,
            );
        }
        for pair in session.samples.as_slices().1.windows(2) {
            draw_sample_segment(
                &painter,
                plot,
                session,
                *component,
                pair,
                time_start,
                time_range,
                minimum,
                value_range,
            );
        }
        if let (Some(left), Some(right)) = (
            session.samples.as_slices().0.last(),
            session.samples.as_slices().1.first(),
        ) {
            draw_sample_segment(
                &painter,
                plot,
                session,
                *component,
                &[*left, *right],
                time_start,
                time_range,
                minimum,
                value_range,
            );
        }
    }
    ui.horizontal_wrapped(|ui| {
        for component in components {
            let value = component_value(last, session.quantity, component);
            ui.colored_label(
                component.color(),
                format!(
                    "{}: {}",
                    component.label(),
                    value.map_or("--".into(), |value| format!("{value:.3}"))
                ),
            );
        }
    });
}

#[allow(clippy::too_many_arguments)]
fn draw_sample_segment(
    painter: &egui::Painter,
    plot: Rect,
    session: &PlotSession,
    component: Component,
    pair: &[crate::plotting::ObjectSample],
    time_start: f64,
    time_range: f64,
    minimum: f32,
    value_range: f32,
) {
    let (Some(a), Some(b)) = (
        component_value(&pair[0], session.quantity, component),
        component_value(&pair[1], session.quantity, component),
    ) else {
        return;
    };
    let point = |sample: &crate::plotting::ObjectSample, value: f32| {
        pos2(
            plot.left() + ((sample.time - time_start) / time_range) as f32 * plot.width(),
            plot.bottom() - (value - minimum) / value_range * plot.height(),
        )
    };
    painter.line_segment(
        [point(&pair[0], a), point(&pair[1], b)],
        Stroke::new(2.0, component.color()),
    );
}
