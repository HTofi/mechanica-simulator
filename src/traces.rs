use crate::model::{ObjectId, Scene, Tracer, Vec2};
use crate::physics::Physics;
use std::collections::{HashMap, VecDeque};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TracePoint {
    pub time: f64,
    pub position: Vec2,
}

#[derive(Default)]
pub struct TraceSession {
    pub points: VecDeque<TracePoint>,
}

impl TraceSession {
    pub fn record(&mut self, time: f64, position: Vec2, duration: f64) {
        if let Some(last) = self.points.back() {
            if last.time == time {
                return;
            }
            if last.time > time {
                self.points.clear();
            }
        }
        self.points.push_back(TracePoint { time, position });
        self.prune(time, duration);
    }

    pub fn prune(&mut self, time: f64, duration: f64) {
        let cutoff = time - duration;
        while self
            .points
            .front()
            .is_some_and(|point| point.time <= cutoff)
        {
            self.points.pop_front();
        }
    }
}

pub fn record_traces(
    traces: &mut HashMap<ObjectId, TraceSession>,
    scene: &Scene,
    physics: &Physics,
    time: f64,
) {
    traces.retain(|id, _| scene.tracers.iter().any(|tracer| tracer.id == *id));
    for tracer in &scene.tracers {
        if let Some(position) = physics.world_point(tracer.body, tracer.local_anchor) {
            traces
                .entry(tracer.id)
                .or_default()
                .record(time, position, tracer.duration);
        }
    }
}

pub fn reset_traces(
    traces: &mut HashMap<ObjectId, TraceSession>,
    scene: &Scene,
    physics: &Physics,
    time: f64,
) {
    traces.clear();
    record_traces(traces, scene, physics, time);
}

pub fn prune_traces(traces: &mut HashMap<ObjectId, TraceSession>, scene: &Scene, time: f64) {
    traces.retain(|id, _| scene.tracers.iter().any(|tracer| tracer.id == *id));
    for tracer in &scene.tracers {
        if let Some(session) = traces.get_mut(&tracer.id) {
            session.prune(time, tracer.duration);
        }
    }
}

pub fn faded_color(tracer: &Tracer, time: f64, point_time: f64) -> [u8; 4] {
    let age = (time - point_time).max(0.0);
    let remaining = (1.0 - age / tracer.duration).clamp(0.0, 1.0);
    let mut color = tracer.color;
    color[3] = (f64::from(color[3]) * remaining).round() as u8;
    color
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Body, DEFAULT_TRACER_DURATION, DEFAULT_TRACER_STROKE_WIDTH, Shape};
    use crate::physics::FIXED_DT;

    fn tracer(id: ObjectId, body: ObjectId) -> Tracer {
        Tracer {
            id,
            body,
            local_anchor: Vec2::new(0.5, 0.0),
            color: [80, 160, 240, 200],
            stroke_width: DEFAULT_TRACER_STROKE_WIDTH,
            duration: DEFAULT_TRACER_DURATION,
        }
    }

    #[test]
    fn samples_follow_moving_and_rotating_body_anchor() {
        let mut scene = Scene {
            gravity: Vec2::ZERO,
            ..Scene::default()
        };
        let mut body = Body::new(1, Shape::Circle { radius: 0.5 }, Vec2::ZERO);
        body.linear_velocity = Vec2::new(1.0, 0.5);
        body.angular_velocity = 1.0;
        scene.bodies.push(body);
        scene.tracers.push(tracer(2, 1));
        let mut physics = Physics::new(&scene);
        let mut traces = HashMap::new();
        record_traces(&mut traces, &scene, &physics, 0.0);
        for _ in 0..120 {
            physics.step(&mut scene, None);
        }
        record_traces(&mut traces, &scene, &physics, 1.0);

        let session = &traces[&2];
        assert_eq!(session.points.len(), 2);
        assert_eq!(session.points[0].position, Vec2::new(0.5, 0.0));
        let expected = physics.world_point(1, Vec2::new(0.5, 0.0)).unwrap();
        assert_eq!(session.points[1].position, expected);
        assert!(session.points[1].position.distance(Vec2::new(1.0, 0.5)) > 0.01);
    }

    #[test]
    fn duration_expiry_and_shortening_prune_old_points() {
        let mut session = TraceSession::default();
        session.record(0.0, Vec2::ZERO, 2.0);
        session.record(1.0, Vec2::new(1.0, 0.0), 2.0);
        session.record(2.0, Vec2::new(2.0, 0.0), 2.0);
        assert_eq!(session.points.len(), 2);
        session.prune(2.0, 1.0);
        assert_eq!(session.points.len(), 1);
        session.record(3.0, Vec2::new(3.0, 0.0), 1.0);
        assert_eq!(session.points.len(), 1);
        assert_eq!(session.points[0].time, 3.0);
        session.record(4.0, Vec2::new(4.0, 0.0), 1.0);
        assert_eq!(session.points.len(), 1);
        assert_eq!(session.points[0].time, 4.0);
    }

    #[test]
    fn duplicate_timestamps_do_not_add_samples() {
        let mut session = TraceSession::default();
        session.record(1.0, Vec2::ZERO, 10.0);
        session.record(1.0, Vec2::new(2.0, 0.0), 10.0);
        assert_eq!(session.points.len(), 1);
        assert_eq!(session.points[0].position, Vec2::ZERO);
        let next = 1.0 + f64::from(FIXED_DT);
        session.record(next, Vec2::new(2.0, 0.0), 10.0);
        assert_eq!(session.points.len(), 2);
    }

    #[test]
    fn color_fades_linearly_to_zero() {
        let tracer = tracer(2, 1);
        assert_eq!(faded_color(&tracer, 5.0, 5.0), tracer.color);
        assert_eq!(faded_color(&tracer, 10.0, 5.0), [80, 160, 240, 100]);
        assert_eq!(faded_color(&tracer, 15.0, 5.0), [80, 160, 240, 0]);
        assert_eq!(faded_color(&tracer, 16.0, 5.0), [80, 160, 240, 0]);
    }
}
