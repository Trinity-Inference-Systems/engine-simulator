//! The classical fourth-order Runge–Kutta step on a state slice, with scratch buffers
//! allocated once (no allocation per step).

use crate::error::CycleError;

/// Scratch of the Runge–Kutta step.
#[derive(Clone, Debug)]
pub struct Rk4 {
    k: [Vec<f64>; 4],
    yt: Vec<f64>,
}

impl Rk4 {
    /// Scratch for a state of `n` entries.
    #[must_use]
    pub fn new(n: usize) -> Self {
        Self {
            k: [vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]],
            yt: vec![0.0; n],
        }
    }

    /// One step of size `h` on `y` with right-hand side `f(stage, y, dydt)`; the stage
    /// index (0 to 3) lets `f` know which evaluation it is.
    ///
    /// # Errors
    ///
    /// The first error of `f`; `y` is then unchanged.
    pub fn step<F>(&mut self, y: &mut [f64], h: f64, mut f: F) -> Result<(), CycleError>
    where
        F: FnMut(usize, &[f64], &mut [f64]) -> Result<(), CycleError>,
    {
        let n = y.len();
        let [k1, k2, k3, k4] = &mut self.k;
        let yt = &mut self.yt;
        f(0, y, k1)?;
        for i in 0..n {
            yt[i] = y[i] + 0.5 * h * k1[i];
        }
        f(1, yt, k2)?;
        for i in 0..n {
            yt[i] = y[i] + 0.5 * h * k2[i];
        }
        f(2, yt, k3)?;
        for i in 0..n {
            yt[i] = y[i] + h * k3[i];
        }
        f(3, yt, k4)?;
        for i in 0..n {
            y[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        Ok(())
    }
}
