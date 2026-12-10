//! Transactional RTT frame staging. Commit the cursor only for complete frames.
//! No wait loops and no dependence on the probe-selected RTT blocking flag.
pub struct Frame {
    cursor: usize,
    failed: bool,
}
impl Frame {
    pub const fn new() -> Self {
        Self {
            cursor: 0,
            failed: false,
        }
    }
    pub fn begin(&mut self, write: usize) {
        self.cursor = write;
        self.failed = false;
    }
    pub fn write(&mut self, buffer: &mut [u8], read: usize, bytes: &[u8]) {
        if self.failed {
            return;
        }
        if read >= buffer.len() || self.cursor >= buffer.len() || buffer.len() < 2 {
            self.failed = true;
            return;
        }
        let available = (read + buffer.len() - self.cursor - 1) % buffer.len();
        if bytes.len() > available {
            self.failed = true;
            return;
        }
        for byte in bytes {
            buffer[self.cursor] = *byte;
            self.cursor = (self.cursor + 1) % buffer.len();
        }
    }
    pub fn commit(&self) -> Option<usize> {
        if self.failed { None } else { Some(self.cursor) }
    }
}
