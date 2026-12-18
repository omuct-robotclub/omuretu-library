use embedded_can::Id;

pub struct CanFrame {
    id: Id,
    bytes: [u8; 8],
    len: usize,
}

impl CanFrame {
    pub fn new(id: impl Into<Id>, bytes: &[u8], len: usize) -> Option<Self> {
        let mut buf = [0_u8; 8];
        if len > buf.len() || len > bytes.len() {
            return None;
        }
        buf[..len].copy_from_slice(&bytes[..len]);
        Some(Self {
            id: id.into(),
            bytes: buf,
            len,
        })
    }
    pub fn id(&self) -> &Id {
        &self.id
    }
    pub fn bytes(&self) -> &[u8; 8] {
        &self.bytes
    }
    pub fn len(&self) -> &usize {
        &self.len
    }

    pub fn id_mut(&mut self) -> &Id {
        &mut self.id
    }
    pub fn bytes_mut(&mut self) -> &[u8; 8] {
        &mut self.bytes
    }
    pub fn len_mut(&mut self) -> &usize {
        &mut self.len
    }
}

pub trait CanTx {
    type Error;
    async fn write(&mut self, frame: &CanFrame) -> Result<(), Self::Error>;
}

pub trait CanRx {
    type Error;
    async fn read(&mut self) -> Result<CanFrame, Self::Error>;
}
