//! Dense LU factorization with partial pivoting for small systems.

use crate::error::SolveError;

/// LU factors of a dense `n x n` matrix with partial (row) pivoting.
///
/// The factorization stores, in row-major order in a single buffer of length
/// `n * n`, the unit lower-triangular multipliers of `L` (strictly below the
/// diagonal) and the upper triangular factor `U` (on and above the diagonal),
/// together with the row permutation applied during elimination, such that
///
/// ```text
/// P A = L U
/// ```
///
/// (`P` is the permutation recorded by [`LuFactors::factor`]). This is the
/// classical Doolittle scheme with partial pivoting (Golub and Van Loan,
/// *Matrix Computations*, section 4.3; Trefethen and Bau, *Numerical Linear
/// Algebra*, section 12.2). A zero pivot in column `k` makes the matrix
/// singular and is reported as [`SolveError::Singular`].
///
/// [`LuFactors::factor_in_place`] reuses an existing factorization's buffers,
/// so a loop that factors and solves many matrices of the same size performs
/// no heap allocation after the first iteration.
pub struct LuFactors {
    lu: Vec<f64>,
    piv: Vec<u32>,
    n: usize,
    factored: bool,
}

impl LuFactors {
    /// Create an empty factorization sized for an `n x n` matrix.
    ///
    /// The buffers are allocated once here and reused by
    /// [`LuFactors::factor_in_place`], so a loop that factors and solves many
    /// matrices of the same size performs no further allocation.
    pub fn new(n: usize) -> LuFactors {
        LuFactors {
            lu: vec![0.0; n * n],
            piv: vec![0_u32; n],
            n,
            factored: false,
        }
    }

    /// Factor the row-major `n x n` matrix `a` (length at least `n * n`).
    ///
    /// # Errors
    ///
    /// Returns [`SolveError::Singular`] if a zero or non-finite pivot is
    /// encountered. Entries of `a` must be finite; non-finite entries other
    /// than pivots propagate through the factors.
    pub fn factor(a: &[f64], n: usize) -> Result<LuFactors, SolveError> {
        debug_assert!(a.len() >= n * n);
        let mut s = LuFactors::new(n);
        s.factor_in_place(a, n)?;
        Ok(s)
    }

    /// Factor `a` into this solver, reusing its buffers (no allocation once
    /// the buffers are large enough).
    ///
    /// # Errors
    ///
    /// Same as [`LuFactors::factor`].
    pub fn factor_in_place(&mut self, a: &[f64], n: usize) -> Result<(), SolveError> {
        debug_assert!(a.len() >= n * n);
        self.factored = false;
        self.n = n;
        self.lu.clear();
        self.lu.extend_from_slice(&a[..n * n]);
        if let Some(pos) = self.lu.iter().position(|v| !v.is_finite()) {
            return Err(SolveError::Singular { column: pos % n });
        }
        self.piv.clear();
        for k in 0..n {
            // Partial pivoting: largest magnitude entry in column k, rows k..n.
            let mut p = k;
            let mut maxabs = self.lu[k * n + k].abs();
            for i in k + 1..n {
                let v = self.lu[i * n + k].abs();
                if v > maxabs {
                    maxabs = v;
                    p = i;
                }
            }
            let pivot = self.lu[p * n + k];
            if pivot == 0.0 || !pivot.is_finite() {
                return Err(SolveError::Singular { column: k });
            }
            if p != k {
                for j in 0..n {
                    self.lu.swap(k * n + j, p * n + j);
                }
            }
            self.piv.push(p as u32);
            // Elimination: store multipliers in the strict lower triangle.
            let pk = self.lu[k * n + k];
            let (head, tail) = self.lu.split_at_mut((k + 1) * n);
            let row_k = &head[k * n + k + 1..k * n + n];
            for row_i in tail.chunks_exact_mut(n) {
                let aik = row_i[k];
                if aik == 0.0 {
                    continue;
                }
                let m = aik / pk;
                row_i[k] = m;
                for (dst, &rk) in row_i[k + 1..].iter_mut().zip(row_k) {
                    *dst -= m * rk;
                }
            }
        }
        self.factored = true;
        Ok(())
    }

    /// Solve `A x = b` in place: `b` is overwritten with `x`.
    ///
    /// Applies the stored row permutation, forward-substitutes against the
    /// unit lower factor and back-substitutes against the upper factor.
    /// Takes `&self`, so one factorization can be reused for many right-hand
    /// sides without allocation.
    ///
    /// # Domain
    ///
    /// `b` must have length at least `self.dim()`. The matrix must have been
    /// factored successfully (non-singular).
    pub fn solve(&self, b: &mut [f64]) {
        debug_assert!(self.factored, "LuFactors::solve called before factoring");
        debug_assert!(b.len() >= self.n);
        if !self.factored {
            let m = self.n.min(b.len());
            b[..m].fill(f64::NAN);
            return;
        }
        let n = self.n;
        let b = &mut b[..n];
        for (k, &p) in self.piv.iter().enumerate() {
            let p = p as usize;
            if p != k {
                b.swap(k, p);
            }
        }
        for i in 1..n {
            let row = &self.lu[i * n..i * n + i];
            let mut s = b[i];
            for (&lij, &bj) in row.iter().zip(&b[..i]) {
                s -= lij * bj;
            }
            b[i] = s;
        }
        for i in (0..n).rev() {
            let row = &self.lu[i * n..i * n + n];
            let mut s = b[i];
            for (&uij, &bj) in row[i + 1..].iter().zip(&b[i + 1..]) {
                s -= uij * bj;
            }
            b[i] = s / row[i];
        }
    }

    /// Dimension `n` of the factored matrix.
    pub fn dim(&self) -> usize {
        self.n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A well-conditioned, strictly diagonally dominant 6x6 system with a
    /// known solution x = (1, -2, 3, -4, 5, -6): b is formed independently
    /// in the test and the residual A x - b must vanish to roundoff.
    #[test]
    fn solves_well_conditioned_six_by_six() {
        let a: Vec<f64> = vec![
            4.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0, 5.0, 2.0, 0.0, 1.0, 0.0, 0.0, 2.0, 6.0, 1.0, 0.0,
            1.0, 1.0, 0.0, 1.0, 7.0, 2.0, 0.0, 0.0, 1.0, 0.0, 2.0, 8.0, 1.0, 0.0, 0.0, 1.0, 0.0,
            1.0, 9.0,
        ];
        let n = 6;
        let x_true = [1.0f64, -2.0, 3.0, -4.0, 5.0, -6.0];
        let mut b = vec![0.0; n];
        for i in 0..n {
            let mut s = 0.0;
            for j in 0..n {
                s += a[i * n + j] * x_true[j];
            }
            b[i] = s;
        }
        let lu = LuFactors::factor(&a, n).expect("nonsingular");
        let mut x = b.clone();
        lu.solve(&mut x);
        let mut residual = 0.0_f64;
        for i in 0..n {
            let mut s = 0.0;
            for j in 0..n {
                s += a[i * n + j] * x[j];
            }
            residual = residual.max((s - b[i]).abs());
            // the solve must also recover the known solution
            assert!((x[i] - x_true[i]).abs() < 1.0e-12, "component {i}");
        }
        assert!(residual < 1.0e-12, "residual = {residual:e}");
    }

    /// factor_in_place reuses buffers: factor a second, different matrix into
    /// the same LuFactors and solve it.
    #[test]
    fn factor_in_place_reuses() {
        let a1: Vec<f64> = vec![2.0, 0.0, 0.0, 3.0]; // diag(2, 3)
        let mut lu = LuFactors::factor(&a1, 2).expect("nonsingular");
        let mut b = vec![2.0, 3.0];
        lu.solve(&mut b);
        assert_eq!(b, vec![1.0, 1.0]);

        let a2: Vec<f64> = vec![1.0, 2.0, 3.0, 4.0]; // [[1,2],[3,4]], pivot 3
        lu.factor_in_place(&a2, 2).expect("nonsingular");
        let mut b2 = vec![5.0, 11.0]; // A2 * (1, 2)
        lu.solve(&mut b2);
        assert!((b2[0] - 1.0).abs() < 1.0e-14 && (b2[1] - 2.0).abs() < 1.0e-14);
        assert_eq!(lu.dim(), 2);
    }

    /// Rank-deficient matrices are reported as singular, never a panic.
    #[test]
    fn singular_matrices_are_errors() {
        // all-ones 6x6: rank 1, zero pivot in column 1
        let a = vec![1.0; 36];
        assert!(matches!(
            LuFactors::factor(&a, 6),
            Err(SolveError::Singular { .. })
        ));
        // 1x1 zero matrix
        assert!(matches!(
            LuFactors::factor(&[0.0], 1),
            Err(SolveError::Singular { column: 0 })
        ));
        // zero row among identity-like rows
        let a = vec![
            1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
        ];
        assert!(matches!(
            LuFactors::factor(&a, 3),
            Err(SolveError::Singular { .. })
        ));
    }

    /// The empty (0x0) factorization is valid and solves the empty vector.
    #[test]
    fn empty_system() {
        let lu = LuFactors::factor(&[], 0).expect("empty is fine");
        assert_eq!(lu.dim(), 0);
        let mut b: Vec<f64> = vec![];
        lu.solve(&mut b);
        assert!(b.is_empty());
    }
}
