use crate::model::{ObjectId, Vec2};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    Select,
    Box,
    Circle,
    Polygon,
    Plane,
    Axle,
    Spring,
    Delete,
}

impl Tool {
    pub const ALL: [Self; 8] = [
        Self::Select,
        Self::Box,
        Self::Circle,
        Self::Polygon,
        Self::Plane,
        Self::Axle,
        Self::Spring,
        Self::Delete,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Select => "Select / Drag",
            Self::Box => "Box",
            Self::Circle => "Circle",
            Self::Polygon => "Polygon",
            Self::Plane => "Ground",
            Self::Axle => "Axle",
            Self::Spring => "Spring",
            Self::Delete => "Delete",
        }
    }

    pub fn icon(self) -> &'static str {
        match self {
            Self::Select => "↖",
            Self::Box => "■",
            Self::Circle => "●",
            Self::Polygon => "▲",
            Self::Plane => "━",
            Self::Axle => "⊙",
            Self::Spring => "∿",
            Self::Delete => "×",
        }
    }

    pub fn icon_color(self) -> [u8; 3] {
        match self {
            Self::Select => [240, 190, 80],
            Self::Box => [255, 145, 100],
            Self::Circle => [90, 210, 255],
            Self::Polygon => [190, 150, 255],
            Self::Plane => [150, 205, 120],
            Self::Axle => [255, 205, 80],
            Self::Spring => [90, 225, 190],
            Self::Delete => [255, 110, 120],
        }
    }

    pub fn shortcut(self) -> &'static str {
        match self {
            Self::Select => "V",
            Self::Box => "B",
            Self::Circle => "C",
            Self::Polygon => "P",
            Self::Plane => "G",
            Self::Axle => "A",
            Self::Spring => "S",
            Self::Delete => "Del",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Select => {
                "Click to select. Drag objects; while playing, the mouse acts like a spring."
            }
            Self::Box => "Drag to draw a box. Hold Shift for a square.",
            Self::Circle => "Drag from the center to set the radius.",
            Self::Polygon => {
                "Click vertices; double-click or press Enter to finish a convex polygon."
            }
            Self::Plane => "Drag to draw a fixed ground segment.",
            Self::Axle => "Click two bodies, or a body and empty space, to place an axle.",
            Self::Spring => "Click two bodies, or a body and empty space, to attach a spring.",
            Self::Delete => "Click an object to delete it and any attached joints.",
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
