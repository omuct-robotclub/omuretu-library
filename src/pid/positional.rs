use crate::pid::controller::{Pid, PidParameter, PidValue};

pub struct PositionalPid<T: PidValue> {
    param: PidParameter<T>,
    pre_err: T,
    integral: T,
}

impl<T: PidValue> PositionalPid<T> {
    pub fn new(param: PidParameter<T>) -> Self {
        Self {
            param,
            pre_err: T::ZERO,
            integral: T::ZERO,
        }
    }
}

impl<T: PidValue> Pid for PositionalPid<T> {
    type Value = T;
    fn calc(&mut self, goal: Self::Value, actual: Self::Value, dt: Self::Value) -> Self::Value {
        let err = goal - actual;
        self.integral += err * dt;
        let dv = if dt == T::ZERO {
            T::ZERO
        } else {
            (err - self.pre_err) / dt
        };
        let out =
            self.param.gain.kp * err + self.param.gain.ki * self.integral + self.param.gain.kd * dv;
        self.pre_err = err;
        out.clamp(self.param.min, self.param.max)
    }
    fn reset(&mut self) {
        self.pre_err = T::ZERO;
        self.integral = T::ZERO;
    }
}
