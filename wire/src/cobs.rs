//! Consistent Overhead Byte Stuffing: the same bytes without a zero among them, so that a zero can
//! mark where a frame ends. Same algorithm as the minidrone's `mini-proto`.

/// Bytes [`encode`] needs for `len` input bytes, without the closing zero.
#[must_use]
pub const fn max_encoded_len(len: usize) -> usize {
    len + len / 254 + 1
}

/// Encode `input` into `out`, no closing zero. Returns the length, or `None` if `out` is too short.
pub fn encode(input: &[u8], out: &mut [u8]) -> Option<usize> {
    if out.len() < max_encoded_len(input.len()) {
        return None;
    }
    let mut code_at = 0;
    let mut n = 1;
    let mut code: u8 = 1;
    for &byte in input {
        if byte != 0 {
            out[n] = byte;
            n += 1;
            code += 1;
        }
        if byte == 0 || code == 0xFF {
            out[code_at] = code;
            code_at = n;
            n += 1;
            code = 1;
        }
    }
    out[code_at] = code;
    Some(n)
}

/// Decode `input`, without its closing zero, into `out`. `None` if it is not valid COBS or `out` is
/// too short.
pub fn decode(input: &[u8], out: &mut [u8]) -> Option<usize> {
    let mut i = 0;
    let mut n = 0;
    while i < input.len() {
        let code = usize::from(input[i]);
        if code == 0 || i + code > input.len() {
            return None;
        }
        for &byte in &input[i + 1..i + code] {
            if byte == 0 {
                return None;
            }
            *out.get_mut(n)? = byte;
            n += 1;
        }
        i += code;
        if code != 0xFF && i < input.len() {
            *out.get_mut(n)? = 0;
            n += 1;
        }
    }
    Some(n)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_every_length_and_pattern() {
        for len in 0..600_usize {
            for every in [1, 2, 7, 254, 255, 1000] {
                let data: Vec<u8> = (0..len)
                    .map(|i| {
                        if i % every == every - 1 {
                            0
                        } else {
                            u8::try_from(i % 255).unwrap() + 1
                        }
                    })
                    .collect();
                let mut enc = [0u8; 700];
                let n = encode(&data, &mut enc).unwrap();
                assert!(enc[..n].iter().all(|&b| b != 0));
                let mut dec = [0u8; 700];
                assert_eq!(decode(&enc[..n], &mut dec), Some(len));
                assert_eq!(&dec[..len], &data[..]);
            }
        }
    }

    #[test]
    fn refuses_damage() {
        let mut out = [0u8; 16];
        assert_eq!(decode(&[5, 1], &mut out), None);
        assert_eq!(decode(&[2, 0], &mut out), None);
        assert_eq!(encode(&[1, 2, 3], &mut out[..3]), None);
    }
}
