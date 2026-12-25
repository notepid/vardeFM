//! Weighted least-squares polynomial fit.

use num_complex::{Complex32, Complex64};

/// Least-squares fit of a polynomial of `order` in the point's index, with complex
/// coefficients, to `y` (point `k` the mean of `w[k]` observations of equal noise).
/// Returns the fitted values and, per point, the variance of the fitted value in
/// units of one observation's noise. `order` must be below the number of points.
pub(crate) fn poly_fit(y: &[Complex32], w: &[f32], order: usize) -> (Vec<Complex32>, Vec<f32>) {
    let n = y.len();
    let mut value = vec![Complex64::new(0.0, 0.0); n];
    let mut variance = vec![0f64; n];
    // Polynomials orthonormal under the weights `w` (Gram-Schmidt): each coefficient is
    // then a plain projection, and their noises are independent and equal.
    let dot = |a: &[f64], b: &[f64]| -> f64 { a.iter().zip(b).zip(w).map(|((a, b), &w)| a * b * w as f64).sum() };
    let mut basis: Vec<Vec<f64>> = Vec::with_capacity(order + 1);
    for _ in 0..=order {
        // The next power: the last polynomial times the index scaled to [-1, 1].
        let mut q: Vec<f64> = match basis.last() {
            None => vec![1.0; n],
            Some(b) => b.iter().enumerate().map(|(k, b)| b * (2.0 * k as f64 / (n - 1) as f64 - 1.0)).collect(),
        };
        for b in &basis {
            let c = dot(&q, b);
            q.iter_mut().zip(b).for_each(|(q, b)| *q -= c * b);
        }
        let norm = dot(&q, &q).sqrt();
        q.iter_mut().for_each(|q| *q /= norm);

        let coef: Complex64 =
            (0..n).map(|k| Complex64::new(y[k].re as f64, y[k].im as f64) * (q[k] * w[k] as f64)).sum();
        for k in 0..n {
            value[k] += coef * q[k];
            variance[k] += q[k] * q[k];
        }
        basis.push(q);
    }
    (
        value.iter().map(|v| Complex32::new(v.re as f32, v.im as f32)).collect(),
        variance.iter().map(|&v| v as f32).collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poly_fit_is_exact_on_polynomials_and_counts_its_noise() {
        let n = 49;
        let w: Vec<f32> = (0..n).map(|k| if k % 6 == 0 { 11.0 } else { 1.0 }).collect();
        // A cubic with complex coefficients.
        let y: Vec<Complex32> = (0..n)
            .map(|k| {
                let x = 2.0 * k as f32 / (n - 1) as f32 - 1.0;
                Complex32::new(0.5 - x + 0.3 * x * x * x, 0.2 + 0.7 * x * x)
            })
            .collect();
        let (value, variance) = poly_fit(&y, &w, 4);
        for (a, b) in value.iter().zip(&y) {
            assert!((a - b).norm() < 1e-4, "{a} vs {b}");
        }
        // Σ w·var is the trace of the hat matrix: the number of coefficients.
        let trace: f32 = variance.iter().zip(&w).map(|(v, w)| v * w).sum();
        assert!((trace - 5.0).abs() < 1e-3, "trace {trace}");
    }
}
