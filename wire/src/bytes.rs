//! A cursor that writes little-endian bytes and remembers if anything did not fit.

pub(crate) struct Put<'a> {
    pub buf: &'a mut [u8],
    pub len: usize,
    pub full: bool,
}

impl<'a> Put<'a> {
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self {
            buf,
            len: 0,
            full: false,
        }
    }

    pub fn bytes(&mut self, src: &[u8]) {
        match self.buf.get_mut(self.len..self.len + src.len()) {
            Some(dst) => {
                dst.copy_from_slice(src);
                self.len += src.len();
            }
            None => self.full = true,
        }
    }

    pub fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }

    /// A length byte and the text, cut at a character border if it is longer than `max`.
    pub fn text(&mut self, s: &str, max: usize) {
        let mut end = s.len().min(max).min(255);
        while !s.is_char_boundary(end) {
            end -= 1;
        }
        #[allow(clippy::cast_possible_truncation)] // at most 255
        self.u8(end as u8);
        self.bytes(&s.as_bytes()[..end]);
    }
}
