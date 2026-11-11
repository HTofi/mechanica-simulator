use crate::model::Scene;

const HISTORY_LIMIT: usize = 100;

#[derive(Default)]
pub struct History {
    undo: Vec<Scene>,
    redo: Vec<Scene>,
}

impl History {
    pub fn record(&mut self, previous: &Scene) {
        self.undo.push(previous.clone());
        if self.undo.len() > HISTORY_LIMIT {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    pub fn undo(&mut self, current: &Scene) -> Option<Scene> {
        let previous = self.undo.pop()?;
        self.redo.push(current.clone());
        Some(previous)
    }

    pub fn redo(&mut self, current: &Scene) -> Option<Scene> {
        let next = self.redo.pop()?;
        self.undo.push(current.clone());
        Some(next)
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    pub fn clear(&mut self) {
        self.undo.clear();
        self.redo.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn undo_and_redo_restore_scenes() {
        let first = Scene::default();
        let second = Scene {
            name: "Second".into(),
            ..Scene::default()
        };
        let mut history = History::default();
        assert!(!history.can_undo());
        assert!(!history.can_redo());
        history.record(&first);
        assert!(history.can_undo());
        assert!(!history.can_redo());
        assert_eq!(history.undo(&second), Some(first.clone()));
        assert!(!history.can_undo());
        assert!(history.can_redo());
        assert_eq!(history.redo(&first), Some(second));
        assert!(history.can_undo());
        assert!(!history.can_redo());
        history.clear();
        assert!(!history.can_undo());
        assert!(!history.can_redo());
    }
}
