use crate::model::{CameraState, Vec2};
use eframe::egui::{Pos2, Rect};

const DEFAULT_VIEW_WIDTH: f32 = 6.0;

#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub center: Vec2,
    pub pixels_per_meter: f32,
    default_view: bool,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            center: Vec2::new(0.0, 1.5),
            pixels_per_meter: 165.0,
            default_view: true,
        }
    }
}

impl From<CameraState> for Camera {
    fn from(state: CameraState) -> Self {
        Self {
            center: state.center,
            pixels_per_meter: state.pixels_per_meter,
            default_view: false,
        }
    }
}

impl From<Camera> for CameraState {
    fn from(camera: Camera) -> Self {
        Self {
            center: camera.center,
            pixels_per_meter: camera.pixels_per_meter,
        }
    }
}

impl Camera {
    pub fn fit_default_view(&mut self, viewport: Rect) {
        if !self.default_view {
            return;
        }
        self.pixels_per_meter = viewport.width() / DEFAULT_VIEW_WIDTH;
        self.center = Vec2::new(0.0, viewport.height() * 0.4 / self.pixels_per_meter);
    }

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
        self.default_view = false;
        self.center += Vec2::new(
            -delta.x / self.pixels_per_meter,
            delta.y / self.pixels_per_meter,
        );
    }

    pub fn zoom_at(&mut self, viewport: Rect, screen: Pos2, factor: f32, kill_radius: Option<f32>) {
        self.default_view = false;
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
            default_view: false,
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
            default_view: false,
        };
        camera.pan_pixels(eframe::egui::vec2(100.0, -40.0));
        assert_eq!(camera.center, Vec2::new(-2.0, -0.8));
    }

    #[test]
    fn default_view_fits_six_meters_and_keeps_ground_visible() {
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(990.0, 600.0));
        let mut camera = Camera::default();
        camera.fit_default_view(viewport);
        let left = camera.screen_to_world(viewport, viewport.left_center());
        let right = camera.screen_to_world(viewport, viewport.right_center());
        assert!((right.x - left.x - DEFAULT_VIEW_WIDTH).abs() < 0.00001);
        assert!((camera.world_to_screen(viewport, Vec2::ZERO).y - 540.0).abs() < 0.00001);

        let resized = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(1200.0, 700.0));
        camera.fit_default_view(resized);
        assert!((resized.width() / camera.pixels_per_meter - DEFAULT_VIEW_WIDTH).abs() < 0.00001);
        camera.pan_pixels(eframe::egui::vec2(10.0, 0.0));
        let center = camera.center;
        camera.fit_default_view(viewport);
        assert_eq!(camera.center, center);
    }

    #[test]
    fn restored_camera_keeps_saved_view() {
        let state = CameraState {
            center: Vec2::new(8.0, -3.0),
            pixels_per_meter: 240.0,
        };
        let mut camera = Camera::from(state);
        let viewport = Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(1200.0, 700.0));
        camera.fit_default_view(viewport);
        assert_eq!(CameraState::from(camera), state);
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
