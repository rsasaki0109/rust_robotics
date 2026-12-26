use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{DMatrix, DVector};

use crate::{OptimizationError, OptimizationResult};

/// Upper-triangular block-sparse symmetric matrix.
pub(crate) struct BlockSparseHessian {
    dimension: usize,
    blocks: BTreeMap<(usize, usize), DMatrix<f64>>,
}

impl BlockSparseHessian {
    pub(crate) fn new(dimension: usize) -> Self {
        Self {
            dimension,
            blocks: BTreeMap::new(),
        }
    }

    pub(crate) fn add_block(
        &mut self,
        row_offset: usize,
        column_offset: usize,
        block: DMatrix<f64>,
    ) {
        debug_assert!(row_offset <= column_offset);
        self.blocks
            .entry((row_offset, column_offset))
            .and_modify(|current| *current += &block)
            .or_insert(block);
    }

    pub(crate) fn add_levenberg_damping(&mut self, damping: f64) {
        for ((row_offset, column_offset), block) in &mut self.blocks {
            if row_offset == column_offset {
                for index in 0..block.nrows().min(block.ncols()) {
                    block[(index, index)] += damping * block[(index, index)].abs().max(1.0);
                }
            }
        }
    }

    pub(crate) fn block_count(&self) -> usize {
        self.blocks.len()
    }

    pub(crate) fn scalar_entries(&self) -> usize {
        self.blocks.values().map(DMatrix::len).sum()
    }

    pub(crate) fn to_dense(&self) -> DMatrix<f64> {
        let mut dense = DMatrix::zeros(self.dimension, self.dimension);
        for (&(row_offset, column_offset), block) in &self.blocks {
            dense
                .view_mut((row_offset, column_offset), (block.nrows(), block.ncols()))
                .copy_from(block);
            if row_offset != column_offset {
                dense
                    .view_mut((column_offset, row_offset), (block.ncols(), block.nrows()))
                    .copy_from(&block.transpose());
            }
        }
        dense
    }

    fn multiply(&self, vector: &DVector<f64>) -> DVector<f64> {
        let mut result = DVector::zeros(self.dimension);
        for (&(row_offset, column_offset), block) in &self.blocks {
            let column = vector.rows(column_offset, block.ncols());
            result
                .rows_mut(row_offset, block.nrows())
                .add_assign(block * column);
            if row_offset != column_offset {
                let row = vector.rows(row_offset, block.nrows());
                result
                    .rows_mut(column_offset, block.ncols())
                    .add_assign(block.transpose() * row);
            }
        }
        result
    }

    fn block_jacobi_inverse(&self) -> Vec<(usize, DMatrix<f64>)> {
        let mut inverses = Vec::new();
        for (&(row, column), block) in &self.blocks {
            if row != column {
                continue;
            }
            let inverse = block.clone().try_inverse().unwrap_or_else(|| {
                DMatrix::from_diagonal(&DVector::from_iterator(
                    block.nrows(),
                    (0..block.nrows()).map(|index| 1.0 / block[(index, index)].abs().max(1.0e-12)),
                ))
            });
            inverses.push((row, inverse));
        }
        inverses
    }

    fn apply_block_jacobi(
        residual: &DVector<f64>,
        inverse_blocks: &[(usize, DMatrix<f64>)],
    ) -> DVector<f64> {
        let mut preconditioned = residual.clone();
        for (offset, inverse) in inverse_blocks {
            let local = residual.rows(*offset, inverse.ncols());
            preconditioned
                .rows_mut(*offset, inverse.nrows())
                .copy_from(&(inverse * local));
        }
        preconditioned
    }

    pub(crate) fn solve_pcg(
        &self,
        right_hand_side: &DVector<f64>,
        max_iterations: usize,
        tolerance: f64,
    ) -> OptimizationResult<(DVector<f64>, usize)> {
        let mut solution = DVector::zeros(self.dimension);
        let mut residual = right_hand_side.clone();
        let inverse_blocks = self.block_jacobi_inverse();
        let mut preconditioned = Self::apply_block_jacobi(&residual, &inverse_blocks);
        let mut direction = preconditioned.clone();
        let mut residual_dot_preconditioned = residual.dot(&preconditioned);
        let threshold = tolerance * (1.0 + right_hand_side.norm());

        if residual.norm() <= threshold {
            return Ok((solution, 0));
        }

        for iteration in 0..max_iterations {
            let matrix_direction = self.multiply(&direction);
            let denominator = direction.dot(&matrix_direction);
            // The system can be well-conditioned but very small near nonlinear
            // convergence, so an absolute epsilon is not a valid breakdown
            // threshold here. PCG only requires positive curvature.
            if !denominator.is_finite() || denominator <= 0.0 {
                return Err(OptimizationError::LinearSolveFailed);
            }
            let alpha = residual_dot_preconditioned / denominator;
            solution += alpha * &direction;
            residual -= alpha * matrix_direction;
            if residual.norm() <= threshold {
                return Ok((solution, iteration + 1));
            }
            preconditioned = Self::apply_block_jacobi(&residual, &inverse_blocks);
            let next_dot = residual.dot(&preconditioned);
            if !next_dot.is_finite() {
                return Err(OptimizationError::NonFiniteValue);
            }
            let beta = next_dot / residual_dot_preconditioned;
            direction = &preconditioned + beta * direction;
            residual_dot_preconditioned = next_dot;
        }
        Err(OptimizationError::LinearSolveFailed)
    }

    /// Exact solve by block elimination. The block with the fewest
    /// neighbours goes first, which keeps the fill-in low. Fails if the
    /// matrix is not positive definite.
    pub(crate) fn solve_cholesky(
        &self,
        right_hand_side: &DVector<f64>,
    ) -> OptimizationResult<DVector<f64>> {
        struct Eliminated {
            offset: usize,
            inverse: DMatrix<f64>,
            /// Blocks to the variables eliminated later.
            row: Vec<(usize, DMatrix<f64>)>,
        }

        // Every off-diagonal block is stored under both of its variables.
        let mut rows: BTreeMap<usize, BTreeMap<usize, DMatrix<f64>>> = BTreeMap::new();
        let mut diagonal: BTreeMap<usize, DMatrix<f64>> = BTreeMap::new();
        for (&(row, column), block) in &self.blocks {
            if row == column {
                diagonal.insert(row, block.clone());
                rows.entry(row).or_default();
            } else {
                rows.entry(row).or_default().insert(column, block.clone());
                rows.entry(column)
                    .or_default()
                    .insert(row, block.transpose());
            }
        }
        let mut queue: BTreeSet<(usize, usize)> = rows
            .iter()
            .map(|(&offset, row)| (row.len(), offset))
            .collect();

        let mut rhs = right_hand_side.clone();
        let mut order = Vec::with_capacity(rows.len());
        while let Some((_, k)) = queue.pop_first() {
            let inverse = diagonal
                .remove(&k)
                .and_then(DMatrix::cholesky)
                .ok_or(OptimizationError::LinearSolveFailed)?
                .inverse();
            let row = rows.remove(&k).unwrap_or_default();
            let rhs_k = rhs.rows(k, inverse.nrows()).into_owned();
            for (&i, to_i) in &row {
                let factor = to_i.transpose() * &inverse;
                rhs.rows_mut(i, factor.nrows()).sub_assign(&factor * &rhs_k);
                if let Some(block) = diagonal.get_mut(&i) {
                    *block -= &factor * to_i;
                }
                let Some(row_i) = rows.get_mut(&i) else {
                    return Err(OptimizationError::LinearSolveFailed);
                };
                queue.remove(&(row_i.len(), i));
                row_i.remove(&k);
                for (&j, to_j) in &row {
                    if j != i {
                        let change = &factor * to_j;
                        row_i
                            .entry(j)
                            .and_modify(|block| *block -= &change)
                            .or_insert_with(|| -change);
                    }
                }
                queue.insert((row_i.len(), i));
            }
            order.push(Eliminated {
                offset: k,
                inverse,
                row: row.into_iter().collect(),
            });
        }

        let mut solution = DVector::zeros(self.dimension);
        for step in order.iter().rev() {
            let dimension = step.inverse.nrows();
            let mut value = rhs.rows(step.offset, dimension).into_owned();
            for (j, block) in &step.row {
                value -= block * solution.rows(*j, block.ncols());
            }
            solution
                .rows_mut(step.offset, dimension)
                .copy_from(&(&step.inverse * value));
        }
        Ok(solution)
    }

    pub(crate) fn solve_schur(
        &self,
        right_hand_side: &DVector<f64>,
        retained_dimension: usize,
    ) -> OptimizationResult<DVector<f64>> {
        if retained_dimension > self.dimension || right_hand_side.len() != self.dimension {
            return Err(OptimizationError::InvalidParameter(
                "Schur partition is outside the linear system".into(),
            ));
        }

        let mut reduced = DMatrix::zeros(retained_dimension, retained_dimension);
        for (&(row, column), block) in &self.blocks {
            if column < retained_dimension {
                reduced
                    .view_mut((row, column), (block.nrows(), block.ncols()))
                    .copy_from(block);
                if row != column {
                    reduced
                        .view_mut((column, row), (block.ncols(), block.nrows()))
                        .copy_from(&block.transpose());
                }
            } else if row >= retained_dimension && row != column {
                return Err(OptimizationError::InvalidParameter(
                    "Schur-eliminated variables must not have off-diagonal coupling".into(),
                ));
            }
        }

        let mut reduced_rhs = right_hand_side.rows(0, retained_dimension).into_owned();
        struct EliminatedBlock {
            offset: usize,
            inverse: DMatrix<f64>,
            cross: DMatrix<f64>,
        }
        let mut eliminated = Vec::new();
        for (&(offset, column), diagonal) in &self.blocks {
            if offset != column || offset < retained_dimension {
                continue;
            }
            let inverse = diagonal
                .clone()
                .try_inverse()
                .ok_or(OptimizationError::LinearSolveFailed)?;
            let mut cross = DMatrix::zeros(retained_dimension, diagonal.nrows());
            for (&(row, block_column), block) in &self.blocks {
                if row < retained_dimension && block_column == offset {
                    cross
                        .view_mut((row, 0), (block.nrows(), block.ncols()))
                        .copy_from(block);
                }
            }
            let rhs = right_hand_side.rows(offset, diagonal.nrows()).into_owned();
            reduced -= &cross * &inverse * cross.transpose();
            reduced_rhs -= &cross * &inverse * rhs;
            eliminated.push(EliminatedBlock {
                offset,
                inverse,
                cross,
            });
        }

        let retained = if retained_dimension == 0 {
            DVector::zeros(0)
        } else {
            reduced
                .lu()
                .solve(&reduced_rhs)
                .ok_or(OptimizationError::LinearSolveFailed)?
        };
        let mut solution = DVector::zeros(self.dimension);
        solution
            .rows_mut(0, retained_dimension)
            .copy_from(&retained);
        for block in eliminated {
            let dimension = block.inverse.nrows();
            let rhs = right_hand_side.rows(block.offset, dimension).into_owned();
            let value = &block.inverse * (rhs - block.cross.transpose() * &retained);
            solution.rows_mut(block.offset, dimension).copy_from(&value);
        }
        Ok(solution)
    }
}

use core::ops::{AddAssign, SubAssign};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_sparse_pcg_matches_dense_solution() {
        let mut matrix = BlockSparseHessian::new(4);
        matrix.add_block(0, 0, DMatrix::from_diagonal_element(2, 2, 4.0));
        matrix.add_block(0, 2, DMatrix::from_element(2, 2, 0.2));
        matrix.add_block(2, 2, DMatrix::from_diagonal_element(2, 2, 3.0));
        let rhs = DVector::from_vec(vec![1.0, 2.0, -1.0, 0.5]);
        let dense_solution = matrix.to_dense().lu().solve(&rhs).unwrap();
        let (sparse_solution, _) = matrix.solve_pcg(&rhs, 50, 1.0e-12).unwrap();
        assert!((dense_solution - sparse_solution).norm() < 1.0e-9);
    }

    #[test]
    fn block_cholesky_matches_dense_solution() {
        // A chain of 3-D blocks with loops and one 2-D block, like a pose
        // graph with a landmark.
        let sizes = [3, 3, 3, 2, 3, 3, 3];
        let offsets: Vec<usize> = (0..sizes.len()).map(|i| sizes[..i].iter().sum()).collect();
        let n = sizes.iter().sum();
        let mut matrix = BlockSparseHessian::new(n);
        let links = [
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 4),
            (4, 5),
            (5, 6),
            (0, 5),
            (1, 6),
        ];
        for (k, &(i, j)) in links.iter().enumerate() {
            let jacobian = |cols: usize, sign: f64| {
                DMatrix::from_fn(3, cols, |r, c| {
                    sign * (f64::from(u8::from(r == c)) + 0.1 * ((k + 2 * r + 3 * c) as f64).sin())
                })
            };
            let (a, b) = (jacobian(sizes[i], -1.0), jacobian(sizes[j], 1.0));
            matrix.add_block(offsets[i], offsets[i], a.transpose() * &a);
            matrix.add_block(offsets[j], offsets[j], b.transpose() * &b);
            matrix.add_block(offsets[i], offsets[j], a.transpose() * &b);
        }
        matrix.add_block(0, 0, DMatrix::identity(3, 3));
        let rhs = DVector::from_fn(n, |i, _| (i as f64).cos());
        let dense = matrix.to_dense().lu().solve(&rhs).unwrap();
        let sparse = matrix.solve_cholesky(&rhs).unwrap();
        assert!((dense - sparse).norm() < 1.0e-9);

        let mut indefinite = BlockSparseHessian::new(2);
        indefinite.add_block(0, 0, DMatrix::from_diagonal_element(2, 2, -1.0));
        assert!(indefinite.solve_cholesky(&DVector::zeros(2)).is_err());
    }

    #[test]
    fn schur_complement_matches_dense_solution() {
        let mut matrix = BlockSparseHessian::new(8);
        matrix.add_block(0, 0, DMatrix::from_diagonal_element(2, 2, 5.0));
        matrix.add_block(0, 2, DMatrix::from_element(2, 3, 0.2));
        matrix.add_block(0, 5, DMatrix::from_element(2, 3, -0.1));
        matrix.add_block(2, 2, DMatrix::from_diagonal_element(3, 3, 4.0));
        matrix.add_block(5, 5, DMatrix::from_diagonal_element(3, 3, 3.0));
        let rhs = DVector::from_iterator(8, (0..8).map(|index| index as f64 - 2.0));
        let dense = matrix.to_dense().lu().solve(&rhs).unwrap();
        let schur = matrix.solve_schur(&rhs, 2).unwrap();
        assert!((dense - schur).norm() < 1.0e-10);
    }
}
