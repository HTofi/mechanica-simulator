use crate::model::{ObjectId, Vec2};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    Select,
    Resize,
    Box,
    Circle,
    Fluid,
    Polygon,
    Axle,
    Spring,
    Glue,
    Tracer,
}

impl Tool {
    pub const ALL: [Self; 10] = [
        Self::Select,
        Self::Resize,
        Self::Box,
        Self::Circle,
        Self::Fluid,
        Self::Polygon,
        Self::Axle,
        Self::Spring,
        Self::Glue,
        Self::Tracer,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Select => "Select / Drag",
            Self::Resize => "Resize",
            Self::Box => "Box",
            Self::Circle => "Disk",
            Self::Fluid => "Liquid",
            Self::Polygon => "Polygon",
            Self::Axle => "Axle",
            Self::Spring => "Spring",
            Self::Glue => "Glue",
            Self::Tracer => "Tracer",
        }
    }

    pub fn icon(self) -> &'static str {
        match self {
            Self::Select => "↖",
            Self::Resize => "⤢",
            Self::Box => "■",
            Self::Circle => "●",
            Self::Fluid => "≈",
            Self::Polygon => "▲",
            Self::Axle => "⊙",
            Self::Spring => "∿",
            Self::Glue => "▣",
            Self::Tracer => "✎",
        }
    }

    pub fn icon_color(self) -> [u8; 3] {
        match self {
            Self::Select => [240, 190, 80],
            Self::Resize => [120, 180, 255],
            Self::Box => [255, 145, 100],
            Self::Circle => [90, 210, 255],
            Self::Fluid => [70, 160, 240],
            Self::Polygon => [190, 150, 255],
            Self::Axle => [255, 205, 80],
            Self::Spring => [90, 225, 190],
            Self::Glue => [200, 170, 255],
            Self::Tracer => [80, 220, 220],
        }
    }

    pub fn shortcut(self) -> &'static str {
        match self {
            Self::Select => "V",
            Self::Resize => "R",
            Self::Box => "B",
            Self::Circle => "D",
            Self::Fluid => "L",
            Self::Polygon => "P",
            Self::Axle => "A",
            Self::Spring => "S",
            Self::Glue => "G",
            Self::Tracer => "T",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Select => {
                "Click bodies or liquids to select them. Drag bodies to move them. Ctrl+click toggles objects in the selection, or drag empty space to select multiple bodies; drag a selected group while paused to move it together. While playing, the mouse acts like a spring."
            }
            Self::Resize => {
                "Drag side handles to resize with the opposite side fixed; drag corners to scale proportionally. Drag the outer rotation handle to rotate. Click objects to choose what to resize; click empty space to return to Select / Drag."
            }
            Self::Box => "Drag to draw a box. Hold Shift for a square.",
            Self::Circle => "Drag from the center to set the radius.",
            Self::Fluid => "Drag to fill a rectangle with liquid particles.",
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
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResizeHandle {
    TopLeft,
    Top,
    TopRight,
    Right,
    BottomRight,
    Bottom,
    BottomLeft,
    Left,
}

impl ResizeHandle {
    pub const ALL: [Self; 8] = [
        Self::TopLeft,
        Self::Top,
        Self::TopRight,
        Self::Right,
        Self::BottomRight,
        Self::Bottom,
        Self::BottomLeft,
        Self::Left,
    ];

    pub fn opposite(self) -> Self {
        match self {
            Self::TopLeft => Self::BottomRight,
            Self::Top => Self::Bottom,
            Self::TopRight => Self::BottomLeft,
            Self::Right => Self::Left,
            Self::BottomRight => Self::TopLeft,
            Self::Bottom => Self::Top,
            Self::BottomLeft => Self::TopRight,
            Self::Left => Self::Right,
        }
    }

    pub fn local_position(self, min: Vec2, max: Vec2) -> Vec2 {
        let center = (min + max) * 0.5;
        match self {
            Self::TopLeft => Vec2::new(min.x, max.y),
            Self::Top => Vec2::new(center.x, max.y),
            Self::TopRight => max,
            Self::Right => Vec2::new(max.x, center.y),
            Self::BottomRight => Vec2::new(max.x, min.y),
            Self::Bottom => Vec2::new(center.x, min.y),
            Self::BottomLeft => min,
            Self::Left => Vec2::new(min.x, center.y),
        }
    }

    pub fn scale(self, min: Vec2, max: Vec2, delta: Vec2) -> Vec2 {
        const EPSILON: f32 = 1e-6;

        let position = self.local_position(min, max);
        let opposite = self.opposite().local_position(min, max);
        match self {
            Self::Left | Self::Right => {
                let width = position.x - opposite.x;
                let denominator = if width.abs() < EPSILON {
                    if width.is_sign_negative() {
                        -EPSILON
                    } else {
                        EPSILON
                    }
                } else {
                    width
                };
                Vec2::new((width + delta.x) / denominator, 1.0)
            }
            Self::Top | Self::Bottom => {
                let height = position.y - opposite.y;
                let denominator = if height.abs() < EPSILON {
                    if height.is_sign_negative() {
                        -EPSILON
                    } else {
                        EPSILON
                    }
                } else {
                    height
                };
                Vec2::new(1.0, (height + delta.y) / denominator)
            }
            _ => {
                let diagonal = position - opposite;
                let denominator = diagonal.length_squared().max(EPSILON);
                let scale = (diagonal + delta).dot(diagonal) / denominator;
                Vec2::new(scale, scale)
            }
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

    fn assert_vec2_near(actual: Vec2, expected: Vec2) {
        assert!((actual.x - expected.x).abs() < 1e-5);
        assert!((actual.y - expected.y).abs() < 1e-5);
    }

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
    fn liquid_tool_uses_l_shortcut() {
        assert_eq!(Tool::Fluid.shortcut(), "L");
    }

    #[test]
    fn disk_tool_uses_d_shortcut_and_label() {
        assert_eq!(Tool::Circle.label(), "Disk");
        assert_eq!(Tool::Circle.shortcut(), "D");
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

    #[test]
    fn resize_handles_include_corners_and_side_midpoints() {
        let min = Vec2::new(-2.0, -1.0);
        let max = Vec2::new(4.0, 3.0);
        let expected = [
            Vec2::new(-2.0, 3.0),
            Vec2::new(1.0, 3.0),
            Vec2::new(4.0, 3.0),
            Vec2::new(4.0, 1.0),
            Vec2::new(4.0, -1.0),
            Vec2::new(1.0, -1.0),
            Vec2::new(-2.0, -1.0),
            Vec2::new(-2.0, 1.0),
        ];
        for (handle, expected) in ResizeHandle::ALL.into_iter().zip(expected) {
            assert_eq!(handle.local_position(min, max), expected);
        }
    }

    #[test]
    fn resize_sides_scale_only_their_axis() {
        let min = Vec2::new(-2.0, -1.0);
        let max = Vec2::new(2.0, 3.0);
        assert_vec2_near(
            ResizeHandle::Right.scale(min, max, Vec2::new(1.0, 9.0)),
            Vec2::new(1.25, 1.0),
        );
        assert_vec2_near(
            ResizeHandle::Left.scale(min, max, Vec2::new(1.0, 9.0)),
            Vec2::new(0.75, 1.0),
        );
        assert_vec2_near(
            ResizeHandle::Top.scale(min, max, Vec2::new(9.0, 2.0)),
            Vec2::new(1.0, 1.5),
        );
        assert_vec2_near(
            ResizeHandle::Bottom.scale(min, max, Vec2::new(9.0, 1.0)),
            Vec2::new(1.0, 0.75),
        );
    }

    #[test]
    fn resize_corners_project_onto_the_original_diagonal() {
        let min = Vec2::ZERO;
        let max = Vec2::new(4.0, 2.0);
        assert_vec2_near(
            ResizeHandle::TopRight.scale(min, max, Vec2::new(2.0, 1.0)),
            Vec2::new(1.5, 1.5),
        );
        assert_vec2_near(
            ResizeHandle::TopRight.scale(min, max, Vec2::new(1.0, 0.0)),
            Vec2::new(1.2, 1.2),
        );
        assert_vec2_near(
            ResizeHandle::BottomLeft.scale(min, max, Vec2::new(-2.0, -1.0)),
            Vec2::new(1.5, 1.5),
        );
    }

    #[test]
    fn resize_opposites_are_symmetric() {
        let expected = [
            ResizeHandle::BottomRight,
            ResizeHandle::Bottom,
            ResizeHandle::BottomLeft,
            ResizeHandle::Left,
            ResizeHandle::TopLeft,
            ResizeHandle::Top,
            ResizeHandle::TopRight,
            ResizeHandle::Right,
        ];
        for (handle, opposite) in ResizeHandle::ALL.into_iter().zip(expected) {
            assert_eq!(handle.opposite(), opposite);
            assert_eq!(handle.opposite().opposite(), handle);
        }
    }

    #[test]
    fn resize_handles_support_reversed_drag_directions() {
        let min = Vec2::ZERO;
        let max = Vec2::new(4.0, 2.0);
        assert_vec2_near(
            ResizeHandle::Right.scale(min, max, Vec2::new(-2.0, 0.0)),
            Vec2::new(0.5, 1.0),
        );
        assert_vec2_near(
            ResizeHandle::Right.scale(min, max, Vec2::new(2.0, 0.0)),
            Vec2::new(1.5, 1.0),
        );
        assert_vec2_near(
            ResizeHandle::Top.scale(min, max, Vec2::new(0.0, -1.0)),
            Vec2::new(1.0, 0.5),
        );
        assert_vec2_near(
            ResizeHandle::TopRight.scale(min, max, Vec2::new(-2.0, -1.0)),
            Vec2::new(0.5, 0.5),
        );
    }
}
