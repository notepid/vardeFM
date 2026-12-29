//! `sim` and `sweep` refuse a channel the simulator cannot run before the first
//! burst, with an error instead of a panic.

use std::process::Command;

fn refused(args: &[&str]) -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_vardefm")).args(args).output().unwrap();
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    assert_eq!(out.status.code(), Some(2), "{args:?}: {stderr}");
    stderr
}

#[test]
fn sim_and_sweep_refuse_a_doppler_at_or_above_fs_over_2() {
    for cmd in ["sim", "sweep"] {
        let stderr = refused(&[cmd, "--frames", "1", "--fading", "rayleigh:30000"]);
        assert!(stderr.contains("fs/2") && !stderr.contains("panicked"), "{cmd}: {stderr}");
    }
}

#[test]
fn sim_refuses_an_infinite_keyup() {
    let stderr = refused(&["sim", "--frames", "1", "--keyup", "inf"]);
    assert!(stderr.contains("--keyup") && !stderr.contains("panicked"), "{stderr}");
}

#[test]
fn sim_sweep_and_sim_pair_refuse_a_keyup_not_shorter_than_txdelay() {
    for cmd in ["sim", "sweep", "sim-pair"] {
        let stderr = refused(&[cmd, "--keyup", "0.2", "--txdelay", "0.1"]);
        assert!(stderr.contains("txdelay must be longer than"), "{cmd}: {stderr}");
    }
}

#[test]
fn sim_and_sweep_refuse_a_channel_the_simulator_does_not_know() {
    for cmd in ["sim", "sweep"] {
        let stderr = refused(&[cmd, "--frames", "1", "--channel", "bogus"]);
        assert!(stderr.contains("mic-25k") && !stderr.contains("panicked"), "{cmd}: {stderr}");
        let stderr = refused(&[cmd, "--frames", "1", "--channel", "data-25k:dev=9000"]);
        assert!(stderr.contains("Carson") && !stderr.contains("panicked"), "{cmd}: {stderr}");
    }
}

/// Only `sim` and `sweep` simulate a channel; elsewhere `--channel` is an error
/// rather than a flag that does nothing.
#[test]
fn commands_without_a_simulated_channel_refuse_one() {
    for args in [&["tx-wav", "--out", "x.wav"][..], &["rx-wav", "--in", "x.wav"], &["sim-pair"]] {
        let stderr = refused(&[args, &["--channel", "mic-25k"]].concat());
        assert!(stderr.contains("unexpected argument '--channel'"), "{args:?}: {stderr}");
    }
}

#[test]
fn sim_runs_on_the_channel_asked_for() {
    let out = Command::new(env!("CARGO_BIN_EXE_vardefm"))
        .args(["sim", "--frames", "1", "--channel", "mic-25k"])
        .output()
        .unwrap();
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success() && stdout.contains("channel=mic-25k IF=15000 Hz"), "{stdout}");
}
