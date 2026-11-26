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
        let mut previous = self.undo.pop()?;
        self.redo.push(current.clone());
        previous.copy_settings_from(current);
        Some(previous)
    }

    pub fn redo(&mut self, current: &Scene) -> Option<Scene> {
        let mut next = self.redo.pop()?;
        self.undo.push(current.clone());
        next.copy_settings_from(current);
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

    #[test]
    fn undo_and_redo_preserve_current_settings() {
        let first = Scene {
            name: "First".into(),
            ..Scene::default()
        };
        let current = Scene {
            name: "Current".into(),
            kill_radius: None,
            solver_iterations: 17,
            substeps: 3,
            length_unit: 2.5,
            num_internal_pgs_iterations: 4,
            num_internal_stabilization_iterations: 5,
            max_ccd_substeps: 6,
            normalized_prediction_distance: 0.02,
            normalized_allowed_linear_error: 0.003,
            fluid_particle_radius: 0.12,
            fluid_boundary_force_coefficient: 0.25,
            fluid_min_pressure_iterations: 2,
            fluid_max_pressure_iterations: 70,
            fluid_max_density_error: 0.01,
            fluid_min_divergence_iterations: 3,
            fluid_max_divergence_iterations: 60,
            fluid_max_divergence_error: 0.02,
            ..Scene::default()
        };
        let mut history = History::default();
        history.record(&first);

        let undone = history.undo(&current).unwrap();
        assert_eq!(undone.name, "First");
        let redone = history.redo(&undone).unwrap();
        assert_eq!(redone.name, "Current");

        for restored in [&undone, &redone] {
            assert_eq!(restored.kill_radius, current.kill_radius);
            assert_eq!(restored.solver_iterations, current.solver_iterations);
            assert_eq!(restored.substeps, current.substeps);
            assert_eq!(restored.length_unit, current.length_unit);
            assert_eq!(
                restored.num_internal_pgs_iterations,
                current.num_internal_pgs_iterations
            );
            assert_eq!(
                restored.num_internal_stabilization_iterations,
                current.num_internal_stabilization_iterations
            );
            assert_eq!(restored.max_ccd_substeps, current.max_ccd_substeps);
            assert_eq!(
                restored.normalized_prediction_distance,
                current.normalized_prediction_distance
            );
            assert_eq!(
                restored.normalized_allowed_linear_error,
                current.normalized_allowed_linear_error
            );
            assert_eq!(
                restored.fluid_particle_radius,
                current.fluid_particle_radius
            );
            assert_eq!(
                restored.fluid_boundary_force_coefficient,
                current.fluid_boundary_force_coefficient
            );
            assert_eq!(
                restored.fluid_min_pressure_iterations,
                current.fluid_min_pressure_iterations
            );
            assert_eq!(
                restored.fluid_max_pressure_iterations,
                current.fluid_max_pressure_iterations
            );
            assert_eq!(
                restored.fluid_max_density_error,
                current.fluid_max_density_error
            );
            assert_eq!(
                restored.fluid_min_divergence_iterations,
                current.fluid_min_divergence_iterations
            );
            assert_eq!(
                restored.fluid_max_divergence_iterations,
                current.fluid_max_divergence_iterations
            );
            assert_eq!(
                restored.fluid_max_divergence_error,
                current.fluid_max_divergence_error
            );
        }
    }
}
