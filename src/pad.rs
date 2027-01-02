//! Strict relay for signed pad messages. Ground station never holds a key.
fn hex(b: u8) -> bool {
    b.is_ascii_digit() || (b'a'..=b'f').contains(&b)
}

pub fn request(line: &[u8]) -> Option<[u8; 52]> {
    if line.len() == 52 && line.starts_with(b"DZ1Z") && line[4..].iter().copied().all(hex) {
        return line.try_into().ok();
    }
    None
}

pub fn downlink(bytes: &[u8]) -> Option<&str> {
    let beacon = bytes.len() == 52 && bytes.starts_with(b"DZ1B");
    let ack =
        bytes.len() == 53 && bytes.starts_with(b"DZ1A") && matches!(bytes[20], b'Y' | b'M' | b'F');
    if !(beacon || ack)
        || !bytes[4..20].iter().copied().all(hex)
        || !bytes[bytes.len() - 32..].iter().copied().all(hex)
    {
        return None;
    }
    std::str::from_utf8(bytes).ok()
}

#[derive(Default)]
pub struct Lines(Vec<u8>);
impl Lines {
    pub fn push(&mut self, b: u8) -> Option<[u8; 52]> {
        if b == b'\n' {
            let frame = request(&self.0);
            self.0.clear();
            frame
        } else {
            if self.0.len() < 53 {
                self.0.push(b);
            }
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn strict_frames() {
        assert!(request(b"calibrate").is_none());
        assert!(downlink(b"DZ1B").is_none());
        let mut line = Lines::default();
        let body = format!("DZ1Z{}", "0".repeat(48));
        for b in body.bytes() {
            assert!(line.push(b).is_none());
        }
        assert_eq!(line.push(b'\n').unwrap().as_slice(), body.as_bytes());
        assert!(downlink(body.as_bytes()).is_none());
        assert!(downlink(body.replace("DZ1Z", "DZ1B").as_bytes()).is_some());
        let ack = format!("DZ1A{}Y{}", "a".repeat(16), "b".repeat(32));
        assert!(downlink(ack.as_bytes()).is_some());
        assert!(downlink(ack.replace('Y', "X").as_bytes()).is_none());
    }
}
