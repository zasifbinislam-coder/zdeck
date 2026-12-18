//! CRC32 exactly as the PX4/ArduPilot bootloader computes it for `PROTO_GET_CRC`:
//! standard reflected polynomial 0xEDB88320, but **initial state 0 and no final XOR**,
//! over the whole application flash area (image followed by 0xFF erase padding).
const fn make_table() -> [u32; 256] {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}

static TABLE: [u32; 256] = make_table();

pub fn crc32_update(mut state: u32, data: &[u8]) -> u32 {
    for &b in data {
        state = TABLE[((state ^ b as u32) & 0xff) as usize] ^ (state >> 8);
    }
    state
}

/// Bootloader CRC of `image` as it will sit in a flash of `flash_size` bytes.
pub fn bootloader_crc(image: &[u8], flash_size: usize) -> u32 {
    let mut state = crc32_update(0, image);
    let pad = [0xFFu8; 256];
    let mut remaining = flash_size.saturating_sub(image.len());
    while remaining > 0 {
        let n = remaining.min(pad.len());
        state = crc32_update(state, &pad[..n]);
        remaining -= n;
    }
    state
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_matches_standard_crc32() {
        // Standard CRC-32 = init !0, final XOR !0. Check value for "123456789".
        assert_eq!(crc32_update(0xFFFF_FFFF, b"123456789") ^ 0xFFFF_FFFF, 0xCBF4_3926);
    }

    #[test]
    fn padding_equals_explicit_ff() {
        let img = [1u8, 2, 3, 4, 5, 6, 7, 8];
        let mut full = img.to_vec();
        full.resize(1024, 0xFF);
        assert_eq!(bootloader_crc(&img, 1024), crc32_update(0, &full));
    }
}
