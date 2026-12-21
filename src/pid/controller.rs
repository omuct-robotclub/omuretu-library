use core::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Sub, SubAssign};

pub trait PidValue:
    Copy
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign
    + DivAssign
{
    const ZERO: Self;
    fn clamp(self, min: Self, max: Self) -> Self {
        assert!(min <= max);
        if self < min {
            return min;
        }
        if self > max {
            return max;
        }
        self
    }
}

impl PidValue for f32 {
    const ZERO: Self = 0.0;
}

impl PidValue for f64 {
    const ZERO: Self = 0.0;
}

pub trait Pid {
    type Value: PidValue;
    fn calc(&mut self, goal: Self::Value, actual: Self::Value, dt: Self::Value) -> Self::Value;
    fn reset(&mut self);
}

pub struct PidGain<T: PidValue> {
    pub kp: T,
    pub ki: T,
    pub kd: T,
}

pub struct PidParameter<T: PidValue> {
    pub gain: PidGain<T>,
    pub min: T,
    pub max: T,
}
