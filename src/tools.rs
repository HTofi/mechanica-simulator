use crate::model::{ObjectId, Vec2};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    Select,
    Box,
    Circle,
    Polygon,
    Axle,
    Spring,
    Glue,
    Tracer,
    Delete,
}

impl Tool {
    pub const ALL: [Self; 9] = [
        Self::Select,
        Self::Box,
        Self::Circle,
        Self::Polygon,
        Self::Axle,
        Self::Spring,
        Self::Glue,
        Self::Tracer,
        Self::Delete,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Select => "Select / Drag",
            Self::Box => "Box",
            Self::Circle => "Circle",
            Self::Polygon => "Polygon",
            Self::Axle => "Axle",
            Self::Spring => "Spring",
            Self::Glue => "Glue",
            Self::Tracer => "Tracer",
            Self::Delete => "Delete",
        }
    }

    pub fn icon(self) -> &'static str {
        match self {
            Self::Select => "↖",
            Self::Box => "■",
            Self::Circle => "●",
            Self::Polygon => "▲",
            Self::Axle => "⊙",
            Self::Spring => "∿",
            Self::Glue => "▣",
            Self::Tracer => "✎",
            Self::Delete => "×",
        }
    }

    pub fn icon_color(self) -> [u8; 3] {
        match self {
            Self::Select => [240, 190, 80],
            Self::Box => [255, 145, 100],
            Self::Circle => [90, 210, 255],
            Self::Polygon => [190, 150, 255],
            Self::Axle => [255, 205, 80],
            Self::Spring => [90, 225, 190],
            Self::Glue => [200, 170, 255],
            Self::Tracer => [80, 220, 220],
            Self::Delete => [255, 110, 120],
        }
    }

    pub fn shortcut(self) -> &'static str {
        match self {
            Self::Select => "V",
            Self::Box => "B",
            Self::Circle => "C",
            Self::Polygon => "P",
            Self::Axle => "A",
            Self::Spring => "S",
            Self::Glue => "G",
            Self::Tracer => "T",
            Self::Delete => "Del",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Select => {
                "Click and drag bodies. Drag empty space to select multiple objects; drag a selected group while paused to move it together. While playing, the mouse acts like a spring."
            }
            Self::Box => "Drag to draw a box. Hold Shift for a square.",
            Self::Circle => "Drag from the center to set the radius.",
            Self::Polygon => {
                "Click vertices; double-click or press Enter to finish a convex or concave polygon."
            }
            Self::Axle => {
                "Click a body to attach an axle to the body underneath or the background."
            }
            Self::Spring => "Click two bodies, or a body and empty space, to attach a spring.",
            Self::Glue => "Click a body to glue it to the body underneath or the background.",
            Self::Tracer => {
                "Click a body to trace the clicked point; the tracer follows its rotation."
            }
            Self::Delete => "Click an object to delete it and any attached joints and tracers.",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Endpoint {
    pub body: Option<ObjectId>,
    pub world: Vec2,
}

#[derive(Default)]
pub struct ToolState {
    pub start: Option<Vec2>,
    pub current: Option<Vec2>,
    pub polygon: Vec<Vec2>,
    pub joint_first: Option<Endpoint>,
}

impl ToolState {
    pub fn clear(&mut self) {
        *self = Self::default();
    }
}

pub fn drag_rect_contains(start: Vec2, current: Vec2, point: Vec2) -> bool {
    let min_x = start.x.min(current.x);
    let max_x = start.x.max(current.x);
    let min_y = start.y.min(current.y);
    let max_y = start.y.max(current.y);
    (min_x..=max_x).contains(&point.x) && (min_y..=max_y).contains(&point.y)
}

pub fn snap_to_grid(point: Vec2, spacing: f32) -> Vec2 {
    Vec2::new(
        (point.x / spacing).round() * spacing,
        (point.y / spacing).round() * spacing,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selection_rectangles_work_in_both_directions() {
        let start = Vec2::new(2.0, -1.0);
        let current = Vec2::new(-2.0, 3.0);
        assert!(drag_rect_contains(start, current, Vec2::ZERO));
        assert!(drag_rect_contains(start, current, Vec2::new(-2.0, 3.0)));
        assert!(drag_rect_contains(current, start, Vec2::new(2.0, -1.0)));
        assert!(!drag_rect_contains(start, current, Vec2::new(2.1, 0.0)));
    }

    #[test]
    fn snapping_uses_the_visible_grid_spacing() {
        assert_eq!(
            snap_to_grid(Vec2::new(0.63, -0.63), 0.5),
            Vec2::new(0.5, -0.5)
        );
        assert_eq!(
            snap_to_grid(Vec2::new(0.63, -0.63), 0.25),
            Vec2::new(0.75, -0.75)
        );
    }
}
