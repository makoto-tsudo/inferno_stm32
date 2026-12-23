//! Big-endian reading and writing on fixed buffers.

/// Writes to a fixed buffer. Running out of room is remembered and reported
/// by [`Writer::finish`] instead of panicking.
pub struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
    overflow: bool,
}

impl<'a> Writer<'a> {
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0, overflow: false }
    }
    pub fn pos(&self) -> usize {
        self.pos
    }
    pub fn bytes(&mut self, b: &[u8]) {
        match self.buf.get_mut(self.pos..self.pos + b.len()) {
            Some(d) => {
                d.copy_from_slice(b);
                self.pos += b.len();
            }
            None => self.overflow = true,
        }
    }
    pub fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }
    pub fn u16(&mut self, v: u16) {
        self.bytes(&v.to_be_bytes());
    }
    pub fn u32(&mut self, v: u32) {
        self.bytes(&v.to_be_bytes());
    }
    pub fn u16s(&mut self, v: &[u16]) {
        for x in v {
            self.u16(*x);
        }
    }
    pub fn zeros(&mut self, n: usize) {
        for _ in 0..n {
            self.u8(0);
        }
    }
    pub fn align(&mut self, n: usize) {
        while !self.overflow && !self.pos.is_multiple_of(n) {
            self.u8(0);
        }
    }
    /// Zero-terminated string. Returns its offset.
    pub fn cstr(&mut self, s: &str) -> u16 {
        let at = self.pos as u16;
        self.bytes(s.as_bytes());
        self.u8(0);
        at
    }
    /// Overwrite bytes written earlier.
    pub fn patch(&mut self, at: usize, b: &[u8]) {
        if at + b.len() <= self.pos {
            self.buf[at..at + b.len()].copy_from_slice(b);
        } else {
            self.overflow = true;
        }
    }
    pub fn patch_u16s(&mut self, at: usize, v: &[u16]) {
        for (i, x) in v.iter().enumerate() {
            self.patch(at + 2 * i, &x.to_be_bytes());
        }
    }
    /// Length written, or None if it did not fit.
    pub fn finish(self) -> Option<usize> {
        (!self.overflow).then_some(self.pos)
    }
}

pub fn be16(b: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_be_bytes(b.get(at..at.checked_add(2)?)?.try_into().ok()?))
}

pub fn be32(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_be_bytes(b.get(at..at.checked_add(4)?)?.try_into().ok()?))
}

/// Zero-terminated string at `at` (the end of the buffer also ends it).
pub fn cstr(b: &[u8], at: usize) -> Option<&str> {
    let s = b.get(at..).filter(|s| !s.is_empty())?;
    let end = s.iter().position(|c| *c == 0).unwrap_or(s.len());
    core::str::from_utf8(&s[..end]).ok()
}

/// Copy as much of `s` as fits in `max` bytes to `buf[at..]`.
pub fn put_str(buf: &mut [u8], at: usize, max: usize, s: &str) {
    let n = s.len().min(max);
    buf[at..at + n].copy_from_slice(&s.as_bytes()[..n]);
}
