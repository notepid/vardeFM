/// Streaming cubic (Hermite) resampler.
///
/// Keep one per stream so that the interpolation history and position carry over
/// between chunks. Different rates introduce a delay of two input samples, with
/// silence before the start of the stream. Equal rates pass through without delay.
pub struct Resampler {
    step: f64,
    pos: f64,
    hist: [f32; 4],
}

impl Resampler {
    /// Convert from `from_hz` to `to_hz` samples per second.
    ///
    /// # Panics
    ///
    /// Panics if either rate is zero.
    pub fn new(from_hz: u32, to_hz: u32) -> Self {
        assert!(from_hz > 0 && to_hz > 0, "sample rates must be positive");
        Self { step: from_hz as f64 / to_hz as f64, pos: 0.0, hist: [0.0; 4] }
    }

    /// Feed one input sample and append zero or more output samples to `out`.
    pub fn push(&mut self, x: f32, out: &mut Vec<f32>) {
        if self.step == 1.0 {
            out.push(x);
            return;
        }
        self.hist = [self.hist[1], self.hist[2], self.hist[3], x];
        // Interpolate between hist[1] and hist[2].
        while self.pos < 1.0 {
            let f = self.pos as f32;
            let [y0, y1, y2, y3] = self.hist;
            let c1 = 0.5 * (y2 - y0);
            let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
            let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
            out.push(((c3 * f + c2) * f + c1) * f + y1);
            self.pos += self.step;
        }
        self.pos -= 1.0;
    }

    /// Feed a chunk of input, appending the samples to `out` just as repeated calls to [`Self::push`] do.
    pub fn push_slice(&mut self, input: &[f32], out: &mut Vec<f32>) {
        for &x in input {
            self.push(x, out);
        }
    }
}
