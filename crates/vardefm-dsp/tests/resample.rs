use vardefm_dsp::Resampler;

#[test]
fn resampler_keeps_a_tone() {
    // 1 kHz at 44.1 kHz -> 48 kHz; compare against an ideal 1 kHz at 48 kHz.
    let mut r = Resampler::new(44_100, 48_000);
    let mut out = Vec::new();
    for i in 0..44_100 {
        r.push((2.0 * std::f32::consts::PI * 1000.0 * i as f32 / 44_100.0).sin(), &mut out);
    }
    assert!((out.len() as i64 - 48_000).abs() < 5, "{}", out.len());
    // Output sample k sits at input time (k * step) - 2 samples (interpolation delay).
    let mut err = 0f32;
    for (k, y) in out.iter().enumerate().skip(100).take(40_000) {
        let t = (k as f64 * 44_100.0 / 48_000.0 - 2.0) / 44_100.0;
        let ideal = (2.0 * std::f64::consts::PI * 1000.0 * t).sin() as f32;
        err = err.max((y - ideal).abs());
    }
    assert!(err < 0.01, "max error {err}");
}

#[test]
fn chunks_append_the_same_samples_as_individual_pushes() {
    let input = [0.5, 1.0, -0.3, -1.0, 0.8, 0.1, 0.0, -0.5, 0.25];
    for (from, to) in [(44_100, 48_000), (48_000, 44_100)] {
        let mut single = Resampler::new(from, to);
        let mut expected = vec![0.75];
        for x in input {
            single.push(x, &mut expected);
        }
        let mut chunks = Resampler::new(from, to);
        let mut out = vec![0.75];
        chunks.push_slice(&input[..2], &mut out);
        chunks.push_slice(&[], &mut out);
        chunks.push(input[2], &mut out);
        chunks.push_slice(&input[3..], &mut out);
        assert_eq!(out, expected);
    }
}

#[test]
fn equal_rates_pass_samples_through_without_delay() {
    let mut r = Resampler::new(48_000, 48_000);
    let mut out = Vec::new();
    r.push(1.0, &mut out);
    r.push_slice(&[-0.5, 0.25], &mut out);
    assert_eq!(out, [1.0, -0.5, 0.25]);
}

#[test]
#[should_panic(expected = "sample rates must be positive")]
fn zero_input_rate_is_rejected() {
    Resampler::new(0, 48_000);
}

#[test]
#[should_panic(expected = "sample rates must be positive")]
fn zero_output_rate_is_rejected() {
    Resampler::new(44_100, 0);
}
