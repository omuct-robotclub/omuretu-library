use embedded_can::{Id, StandardId};

use crate::can::io::CanFrame;

pub const M2006_GEAR_RATIO: u16 = 36;
pub const M3508_GEAR_RATIO: u16 = 19;
pub const ANGLE_MAX_VALUE: u16 = 8192;
pub const CURRENT_MAX_VALUE: i16 = 16384;

pub const RX_ID_MIN: u16 = 0x201;
pub const RX_ID_MAX: u16 = 0x208;

pub const TX_ID_GROUP1: u16 = 0x200;
pub const TX_ID_GROUP2: u16 = 0x1FF;

#[derive(Debug, Clone, Copy)]
pub struct RobomasData {
    pub angle: u16,
    pub rpm: i16,
    pub current: i16,
    pub temperature: u8,
}

impl RobomasData {
    pub const fn new() -> Self {
        Self {
            angle: 0,
            rpm: 0,
            current: 0,
            temperature: 0,
        }
    }
    pub fn parse(&mut self, value: [u8; 8]) {
        let chunks: [[u8; 2]; 4] = value.as_chunks::<2>().0.try_into().unwrap();
        let [a, r, c, t] = chunks;
        self.angle = u16::from_be_bytes(a);
        self.rpm = i16::from_be_bytes(r);
        self.current = i16::from_be_bytes(c);
        self.temperature = t[0];
    }
}

impl Default for RobomasData {
    fn default() -> Self {
        Self::new()
    }
}

impl From<[u8; 8]> for RobomasData {
    fn from(value: [u8; 8]) -> Self {
        let mut data = Self::new();
        data.parse(value);
        data
    }
}

pub struct RobomasCore {
    data: [RobomasData; 8],
    output: [[u8; 8]; 2],
}

pub struct RobomasOutputFrame {
    pub id: u16,
    pub output: [u8; 8],
}

impl Default for RobomasCore {
    fn default() -> Self {
        Self::new()
    }
}

impl RobomasCore {
    pub const fn new() -> Self {
        Self {
            data: [RobomasData::new(); 8],
            output: [[0; 8]; 2],
        }
    }
    pub fn parse(&mut self, id: u16, data: [u8; 8]) -> Option<usize> {
        if !(RX_ID_MIN..=RX_ID_MAX).contains(&id) {
            return None;
        }
        let index = (id - RX_ID_MIN) as usize;
        self.data[index].parse(data);
        Some(index)
    }
    pub fn parse_frame(&mut self, frame: &CanFrame) -> Option<usize> {
        if *frame.len() != 8 {
            return None;
        }
        let Id::Standard(id) = frame.id() else {
            return None;
        };
        self.parse(id.as_raw(), *frame.bytes())
    }
    pub fn set_output(&mut self, motor_id: usize, current: i16) {
        if !(1..=8).contains(&motor_id) {
            return;
        }
        let current = current.clamp(-CURRENT_MAX_VALUE, CURRENT_MAX_VALUE);
        let index = motor_id.checked_sub(1);
        let Some(index) = index else {
            return;
        };
        let group = index / 4;
        let offset = (index % 4) * 2;
        self.output[group][offset..offset + 2].copy_from_slice(&current.to_be_bytes());
    }
    pub fn set_output_percent(&mut self, motor_id: usize, percent: f32) {
        let current = (percent * CURRENT_MAX_VALUE as f32) as i16;
        self.set_output(motor_id, current);
    }
    pub fn output_frame(&self) -> [RobomasOutputFrame; 2] {
        [
            RobomasOutputFrame {
                id: TX_ID_GROUP1,
                output: self.output[0],
            },
            RobomasOutputFrame {
                id: TX_ID_GROUP2,
                output: self.output[1],
            },
        ]
    }
    pub fn can_frame(&self) -> [Option<CanFrame>; 2] {
        let frame = self.output_frame();
        frame.map(|f| CanFrame::new(StandardId::new(f.id)?, &f.output, 8))
    }
    pub fn motor_data(&self, motor_id: usize) -> Option<&RobomasData> {
        self.data.get(motor_id.checked_sub(1)?)
    }
    pub fn angle(&self, motor_id: usize) -> Option<u16> {
        Some(self.motor_data(motor_id)?.angle)
    }
    pub fn rpm(&self, motor_id: usize) -> Option<i16> {
        Some(self.motor_data(motor_id)?.rpm)
    }
    pub fn current(&self, motor_id: usize) -> Option<i16> {
        Some(self.motor_data(motor_id)?.current)
    }
    pub fn temperature(&self, motor_id: usize) -> Option<u8> {
        Some(self.motor_data(motor_id)?.temperature)
    }
}
