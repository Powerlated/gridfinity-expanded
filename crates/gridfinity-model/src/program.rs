//! Kernel-neutral construction programs.
//!
//! This module is the boundary between model planning and geometry execution.
//! A [`Program`] is plain data: profiles plus an ordered graph of extrudes,
//! lofts, booleans and fillets. `gridfinity-model` only authors this data;
//! `gridfinity-model-backends` interprets it with a concrete CAD kernel.

use gridfinity_sketch::sketch::Seg;

pub type Profile = Vec<Vec<Seg>>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ShapeId(pub usize);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Boolean {
    Cut,
    Fuse,
    Common,
}

/// A plane used to identify a feature geometrically without naming backend
/// topology.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    pub origin: [f64; 3],
    pub normal: [f64; 3],
}

/// A stable, semantic selection of edges created by a model feature.
#[derive(Clone, Debug, PartialEq)]
pub enum EdgeSelector {
    /// Edges where the stated cavity boundary meets its floor plane.
    CavityFloor { boundary: Vec<Seg>, plane: Plane },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// One shape-producing instruction. Its position in `Program::operations` is
/// the [`ShapeId`] produced by the instruction.
#[derive(Clone, Debug, PartialEq)]
pub enum Operation {
    Input {
        index: usize,
    },
    Prism {
        profile: Profile,
        z: f64,
        dz: f64,
        what: String,
    },
    /// Extrude `profile` far enough to pass completely through `target`.
    /// Bounds and numerical clearance are backend lowering details.
    ExtrudeThrough {
        profile: Profile,
        target: ShapeId,
        what: String,
    },
    Loft {
        sections: Vec<(Profile, f64)>,
        what: String,
    },
    Boolean {
        object: ShapeId,
        tool: ShapeId,
        operation: Boolean,
        what: String,
    },
    CutHalfSpace {
        shape: ShapeId,
        origin: [f64; 3],
        normal: [f64; 3],
        what: String,
    },
    Fillet {
        shape: ShapeId,
        selector: EdgeSelector,
        radius: f64,
        tolerance: f64,
        what: String,
    },
}

/// A postcondition the backend must check after executing the feature graph.
#[derive(Clone, Debug, PartialEq)]
pub enum Validation {
    Valid {
        shape: ShapeId,
        what: String,
    },
    PositiveShells {
        shape: ShapeId,
        count: usize,
        what: String,
    },
    Bounds {
        shape: ShapeId,
        expected: Bounds,
        tolerance: f64,
        what: String,
    },
}

/// An inspectable, replayable construction program.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Program {
    pub operations: Vec<Operation>,
    pub validations: Vec<Validation>,
    pub outputs: Vec<ShapeId>,
    pub input_count: usize,
}

impl Program {
    pub fn output(&self) -> Option<ShapeId> {
        (self.outputs.len() == 1).then(|| self.outputs[0])
    }
}

#[derive(Default)]
pub(crate) struct ProgramBuilder {
    program: Program,
}

impl ProgramBuilder {
    pub(crate) fn new() -> Self {
        Self::default()
    }

    fn push(&mut self, operation: Operation) -> ShapeId {
        let id = ShapeId(self.program.operations.len());
        self.program.operations.push(operation);
        id
    }

    pub(crate) fn input(&mut self) -> ShapeId {
        let index = self.program.input_count;
        self.program.input_count += 1;
        self.push(Operation::Input { index })
    }

    pub(crate) fn prism(
        &mut self,
        profile: Profile,
        z: f64,
        dz: f64,
        what: impl Into<String>,
    ) -> ShapeId {
        self.push(Operation::Prism {
            profile,
            z,
            dz,
            what: what.into(),
        })
    }

    pub(crate) fn extrude_through(
        &mut self,
        profile: Profile,
        target: ShapeId,
        what: impl Into<String>,
    ) -> ShapeId {
        self.push(Operation::ExtrudeThrough {
            profile,
            target,
            what: what.into(),
        })
    }

    pub(crate) fn loft(
        &mut self,
        sections: Vec<(Profile, f64)>,
        what: impl Into<String>,
    ) -> ShapeId {
        self.push(Operation::Loft {
            sections,
            what: what.into(),
        })
    }

    pub(crate) fn boolean(
        &mut self,
        object: ShapeId,
        tool: ShapeId,
        operation: Boolean,
        what: impl Into<String>,
    ) -> ShapeId {
        self.push(Operation::Boolean {
            object,
            tool,
            operation,
            what: what.into(),
        })
    }

    pub(crate) fn cut_half_space(
        &mut self,
        shape: ShapeId,
        origin: [f64; 3],
        normal: [f64; 3],
        what: impl Into<String>,
    ) -> ShapeId {
        self.push(Operation::CutHalfSpace {
            shape,
            origin,
            normal,
            what: what.into(),
        })
    }

    pub(crate) fn fillet(
        &mut self,
        shape: ShapeId,
        selector: EdgeSelector,
        radius: f64,
        tolerance: f64,
        what: impl Into<String>,
    ) -> ShapeId {
        self.push(Operation::Fillet {
            shape,
            selector,
            radius,
            tolerance,
            what: what.into(),
        })
    }

    pub(crate) fn require_valid(&mut self, shape: ShapeId, what: impl Into<String>) {
        self.program.validations.push(Validation::Valid {
            shape,
            what: what.into(),
        });
    }

    pub(crate) fn require_positive_shells(
        &mut self,
        shape: ShapeId,
        count: usize,
        what: impl Into<String>,
    ) {
        self.program.validations.push(Validation::PositiveShells {
            shape,
            count,
            what: what.into(),
        });
    }

    pub(crate) fn require_bounds(
        &mut self,
        shape: ShapeId,
        expected: Bounds,
        tolerance: f64,
        what: impl Into<String>,
    ) {
        self.program.validations.push(Validation::Bounds {
            shape,
            expected,
            tolerance,
            what: what.into(),
        });
    }

    pub(crate) fn finish(mut self, outputs: Vec<ShapeId>) -> Program {
        self.program.outputs = outputs;
        self.program
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bin_is_planned_without_a_backend() {
        let program = crate::gridfinity::plan(&crate::Params::rect(1, 1)).expect("a plan");
        assert_eq!(program.input_count, 0);
        assert_eq!(program.outputs.len(), 1);
        assert!(
            program
                .operations
                .iter()
                .any(|op| matches!(op, Operation::Prism { .. }))
        );
        assert!(
            program
                .operations
                .iter()
                .any(|op| matches!(op, Operation::Loft { .. }))
        );
        assert!(
            program
                .operations
                .iter()
                .any(|op| matches!(op, Operation::Boolean { .. }))
        );
        assert!(
            program
                .operations
                .iter()
                .any(|op| matches!(op, Operation::Fillet { .. }))
        );
        assert!(
            program
                .validations
                .iter()
                .any(|v| matches!(v, Validation::Valid { .. }))
        );
    }

    #[test]
    fn every_shape_dependency_precedes_the_operation_that_uses_it() {
        let program = crate::gridfinity::plan(&crate::Params::rect(2, 2)).expect("a plan");
        for (index, operation) in program.operations.iter().enumerate() {
            let dependencies: Vec<ShapeId> = match operation {
                Operation::Input { .. } | Operation::Prism { .. } | Operation::Loft { .. } => {
                    vec![]
                }
                Operation::ExtrudeThrough { target, .. } => vec![*target],
                Operation::Boolean { object, tool, .. } => vec![*object, *tool],
                Operation::CutHalfSpace { shape, .. } | Operation::Fillet { shape, .. } => {
                    vec![*shape]
                }
            };
            assert!(
                dependencies.iter().all(|id| id.0 < index),
                "operation {index} has a forward dependency: {operation:?}"
            );
        }
    }

    #[test]
    fn a_piece_program_names_each_output_node() {
        use crate::layout::{Axis, SplitLine};
        let mut params = crate::Params::rect(2, 1);
        params.bins[0].split_lines.push(SplitLine {
            axis: Axis::X,
            index: 1,
        });
        let planned = crate::gridfinity::plan_pieces(&params).expect("piece plan");
        assert_eq!(planned.pieces.len(), 2);
        assert_eq!(
            planned.program.outputs,
            planned
                .pieces
                .iter()
                .map(|piece| piece.solid)
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn requested_fillet_radius_is_not_rewritten() {
        let params = crate::Params {
            floor_fillet: 19.8,
            ..crate::Params::rect(1, 1)
        };
        let program = crate::gridfinity::plan(&params).expect("the request can be planned");
        assert!(program.operations.iter().any(|operation| matches!(
            operation,
            Operation::Fillet { radius, .. } if *radius == 19.8
        )));
    }

    #[test]
    fn inner_walls_are_explicit_features_before_the_fillet() {
        let mut params = crate::Params::rect(1, 1);
        params.inner_walls.push(crate::gridfinity::InnerWall {
            x1: 10.0,
            y1: 21.0,
            x2: 32.0,
            y2: 21.0,
            width: 1.25,
            height: Some(8.0),
        });
        let program = crate::gridfinity::plan(&params).expect("an inspectable plan");
        let wall = program
            .operations
            .iter()
            .position(|operation| {
                matches!(
                    operation,
                    Operation::Boolean {
                        operation: Boolean::Fuse,
                        what,
                        ..
                    } if what == "an inner wall"
                )
            })
            .expect("an explicit wall fuse");
        let fillet = program
            .operations
            .iter()
            .position(|operation| matches!(operation, Operation::Fillet { .. }))
            .expect("the requested floor fillet");
        assert!(
            wall < fillet,
            "walls exist before semantic fillet selection"
        );
    }

    #[test]
    fn a_slope_that_cannot_fit_is_refused_instead_of_flattened() {
        let mut params = crate::Params::rect(2, 1);
        params.bins[0].slope = Some(crate::gridfinity::BinSlope {
            angle_deg: 15.0,
            dir: crate::gridfinity::SlopeDir::PlusX,
        });
        let error = crate::gridfinity::plan(&params).expect_err("the slope exceeds the cavity");
        assert_eq!(error.stage, crate::Stage::InvalidParams);
        assert!(
            error.detail.contains("22.507"),
            "exact rise is reported: {error}"
        );
    }
}
