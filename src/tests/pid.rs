use crate::pid::controller::{Pid, PidGain, PidParameter};
use crate::pid::incremental::IncrementalPid;
use crate::pid::positional::PositionalPid;

fn calculate<P: Pid>(pid: &mut P, goal: P::Value, actual: P::Value, dt: P::Value) -> P::Value {
    pid.calc(goal, actual, dt)
}

#[test]
fn proportional_integral_and_derivative_terms() {
    let mut pid = PositionalPid::<f32>::new(PidParameter {
        gain: PidGain {
            kp: 2.0,
            ki: 0.5,
            kd: 1.0,
        },
        min: -100.0,
        max: 100.0,
    });

    // Error = 4, integral = 2, derivative = 8.
    assert_eq!(calculate(&mut pid, 6.0, 2.0, 0.5), 17.0);
    // Error = 2, integral = 3, derivative = -4.
    assert_eq!(calculate(&mut pid, 6.0, 4.0, 0.5), 1.5);
    // Error = -2, integral = 2, derivative = -8.
    assert_eq!(calculate(&mut pid, 6.0, 8.0, 0.5), -11.0);
}

#[test]
fn output_is_clamped_at_both_limits() {
    let mut pid = PositionalPid::<f32>::new(PidParameter {
        gain: PidGain {
            kp: 10.0,
            ki: 0.0,
            kd: 0.0,
        },
        min: -15.0,
        max: 20.0,
    });

    assert_eq!(calculate(&mut pid, 3.0, 0.0, 1.0), 20.0);
    assert_eq!(calculate(&mut pid, 0.0, 3.0, 1.0), -15.0);
    assert_eq!(calculate(&mut pid, 1.0, 0.0, 1.0), 10.0);
}

#[test]
fn zero_dt_preserves_integral_and_skips_derivative() {
    let mut pid = PositionalPid::<f32>::new(PidParameter {
        gain: PidGain {
            kp: 1.0,
            ki: 1.0,
            kd: 1.0,
        },
        min: -100.0,
        max: 100.0,
    });

    assert_eq!(calculate(&mut pid, 2.0, 0.0, 1.0), 6.0);
    // The accumulated integral is still 2; derivative is zero.
    assert_eq!(calculate(&mut pid, 4.0, 0.0, 0.0), 6.0);
    // The previous error was updated to 4, even at zero dt.
    assert_eq!(calculate(&mut pid, 4.0, 0.0, 1.0), 10.0);
}

#[test]
fn reset_clears_integral_and_previous_error_with_f64() {
    let mut pid = PositionalPid::<f64>::new(PidParameter {
        gain: PidGain {
            kp: 1.0,
            ki: 1.0,
            kd: 1.0,
        },
        min: -100.0,
        max: 100.0,
    });
    let controller: &mut dyn Pid<Value = f64> = &mut pid;

    assert_eq!(controller.calc(2.0, 0.0, 0.5), 7.0);
    assert_eq!(controller.calc(2.0, 0.0, 0.5), 4.0);
    controller.reset();
    assert_eq!(controller.calc(2.0, 0.0, 0.5), 7.0);
}

#[test]
fn incremental_pid_accumulates_output_changes() {
    let mut pid = IncrementalPid::<f32>::new(PidParameter {
        gain: PidGain {
            kp: 2.0,
            ki: 0.5,
            kd: 1.0,
        },
        min: -100.0,
        max: 100.0,
    });

    assert_eq!(calculate(&mut pid, 6.0, 4.0, 1.0), 7.0);
    assert_eq!(calculate(&mut pid, 6.0, 3.0, 1.0), 9.5);
    assert_eq!(calculate(&mut pid, 6.0, 5.0, 1.0), 3.0);
}

#[test]
fn incremental_pid_scales_derivative_with_variable_dt() {
    let mut pid = IncrementalPid::<f64>::new(PidParameter {
        gain: PidGain {
            kp: 0.0,
            ki: 0.0,
            kd: 1.0,
        },
        min: -100.0,
        max: 100.0,
    });
    let controller: &mut dyn Pid<Value = f64> = &mut pid;

    assert_eq!(controller.calc(4.0, 0.0, 0.5), 8.0);
    assert_eq!(controller.calc(6.0, 0.0, 1.0), 2.0);
    assert_eq!(controller.calc(8.0, 0.0, 0.25), 8.0);
}

#[test]
fn incremental_pid_clamps_accumulated_output_at_both_limits() {
    let mut pid = IncrementalPid::<f32>::new(PidParameter {
        gain: PidGain {
            kp: 0.0,
            ki: 1.0,
            kd: 0.0,
        },
        min: -2.0,
        max: 2.0,
    });

    let positive = [
        calculate(&mut pid, 1.0, 0.0, 1.0),
        calculate(&mut pid, 1.0, 0.0, 1.0),
        calculate(&mut pid, 1.0, 0.0, 1.0),
    ];
    pid.reset();
    let negative = [
        calculate(&mut pid, 0.0, 1.0, 1.0),
        calculate(&mut pid, 0.0, 1.0, 1.0),
        calculate(&mut pid, 0.0, 1.0, 1.0),
    ];
    assert_eq!((positive, negative), ([1.0, 2.0, 2.0], [-1.0, -2.0, -2.0]));
}

#[test]
fn incremental_pid_handles_zero_dt() {
    let mut pid = IncrementalPid::<f32>::new(PidParameter {
        gain: PidGain {
            kp: 1.0,
            ki: 1.0,
            kd: 1.0,
        },
        min: -100.0,
        max: 100.0,
    });

    assert_eq!(calculate(&mut pid, 2.0, 0.0, 1.0), 6.0);
    assert_eq!(calculate(&mut pid, 4.0, 0.0, 0.0), 6.0);
    assert_eq!(calculate(&mut pid, 4.0, 0.0, 1.0), 10.0);
}

#[test]
fn incremental_pid_reset_clears_output_and_error_history() {
    let mut pid = IncrementalPid::<f64>::new(PidParameter {
        gain: PidGain {
            kp: 1.0,
            ki: 1.0,
            kd: 1.0,
        },
        min: -100.0,
        max: 100.0,
    });
    let controller: &mut dyn Pid<Value = f64> = &mut pid;

    assert_eq!(controller.calc(2.0, 0.0, 1.0), 6.0);
    assert_eq!(controller.calc(1.0, 0.0, 1.0), 3.0);
    controller.reset();
    assert_eq!(controller.calc(2.0, 0.0, 1.0), 6.0);
}
