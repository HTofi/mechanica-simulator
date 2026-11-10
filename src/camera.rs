use crate::model::Vec2;
use eframe::egui::{Pos2, Rect};

#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub center: Vec2,
    pub pixels_per_meter: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            center: Vec2::new(0.0, 4.0),
            pixels_per_meter: 60.0,
        }
    }
}

impl Camera {
    pub fn world_to_screen(self, viewport: Rect, world: Vec2) -> Pos2 {
        let relative = (world - self.center) * self.pixels_per_meter;
        Pos2::new(
            viewport.center().x + relative.x,
            viewport.center().y - relative.y,
        )
    }

    pub fn screen_to_world(self, viewport: Rect, screen: Pos2) -> Vec2 {
        let center = viewport.center();
        Vec2::new(
            self.center.x + (screen.x - center.x) / self.pixels_per_meter,
            self.center.y - (screen.y - center.y) / self.pixels_per_meter,
        )
    }

    pub fn pan_pixels(&mut self, delta: eframe::egui::Vec2) {
        self.center += Vec2::new(
            -delta.x / self.pixels_per_meter,
            delta.y / self.pixels_per_meter,
        );
    }

    pub fn zoom_at(&mut self, viewport: Rect, screen: Pos2, factor: f32, kill_radius: Option<f32>) {
        let minimum = kill_radius.map_or(5.0, |radius| {
            (viewport.width().min(viewport.height()) * 0.85 / (2.0 * radius)).min(5000.0)
        });
        let before = self.screen_to_world(viewport, screen);
        self.pixels_per_meter = (self.pixels_per_meter * factor).clamp(minimum, 5000.0);
        let after = self.screen_to_world(viewport, screen);
        self.center += before - after;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coordinate_round_trip() {
        let camera = Camera {
            center: Vec2::new(3.0, -2.0),
            pixels_per_meter: 75.0,
        };
        let viewport = Rect::from_min_size(Pos2::new(20.0, 40.0), eframe::egui::vec2(800.0, 600.0));
        let world = Vec2::new(-4.5, 8.25);
        let recovered = camera.screen_to_world(viewport, camera.world_to_screen(viewport, world));
        assert!((recovered - world).length() < 0.00001);
    }

    #[test]
    fn panning_follows_pointer() {
        let mut camera = Camera {
            center: Vec2::ZERO,
            pixels_per_meter: 50.0,
        };
        camera.pan_pixels(eframe::egui::vec2(100.0, -40.0));
        assert_eq!(camera.center, Vec2::new(-2.0, -0.8));
    }

    #[test]
    fn zoom_limits_fit_kill_radius_and_show_detail() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(800.0, 600.0));
        let mut camera = Camera::default();
        camera.zoom_at(viewport, viewport.center(), 0.0001, Some(300.0));
        assert!((camera.pixels_per_meter - 0.85).abs() < 0.0001);
        assert!(600.0 * camera.pixels_per_meter <= 600.0 * 0.85 + 0.0001);
        camera.zoom_at(viewport, viewport.center(), 10000.0, None);
        assert_eq!(camera.pixels_per_meter, 5000.0);
        camera.zoom_at(viewport, viewport.center(), 0.0001, None);
        assert_eq!(camera.pixels_per_meter, 5.0);
    }
}
