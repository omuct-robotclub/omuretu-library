use crate::pid::controller::{Pid, PidParameter, PidValue};

pub struct IncrementalPid<T: PidValue> {
    param: PidParameter<T>,
    pre_err: T,
    pre_dv: T,
    out: T,
}

impl<T: PidValue> IncrementalPid<T> {
    pub fn new(param: PidParameter<T>) -> Self {
        Self {
            param,
            pre_err: T::ZERO,
            pre_dv: T::ZERO,
            out: T::ZERO,
        }
    }
}

impl<T: PidValue> Pid for IncrementalPid<T> {
    type Value = T;
    fn calc(&mut self, goal: Self::Value, actual: Self::Value, dt: Self::Value) -> Self::Value {
        let err = goal - actual;
        let prop = err - self.pre_err;
        let dev = if dt == T::ZERO { T::ZERO } else { prop / dt };

        let dv = dev - self.pre_dv;

        let out =
            self.param.gain.kp * prop + self.param.gain.ki * err * dt + self.param.gain.kd * dv;
        self.out = (self.out + out).clamp(self.param.min, self.param.max);
        self.pre_err = err;
        self.pre_dv = dev;

        self.out
    }
    fn reset(&mut self) {
        self.pre_err = T::ZERO;
        self.pre_dv = T::ZERO;
        self.out = T::ZERO;
    }
}
