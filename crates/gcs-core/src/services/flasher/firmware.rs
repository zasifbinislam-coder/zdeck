//! Firmware packages: ArduPilot `.apj` and PX4 `.px4`. Both are JSON with the binary in
//! `image` as base64(zlib(bin)), plus `board_id` used for the hardware safety check.
//! Raw `.bin`/`.hex` are deliberately not accepted: they carry no board ID.
use super::crc::bootloader_crc;
use super::FlashError;
use base64::Engine;
use flate2::read::ZlibDecoder;
use serde::{Deserialize, Serialize};
use std::io::Read;
use std::path::Path;

/// Largest image we will inflate (guards against zip bombs; real images are ≤ 2 MB).
pub const MAX_IMAGE: usize = 16 << 20;

#[derive(Deserialize)]
struct PackageJson {
    magic: Option<String>,
    board_id: u32,
    board_revision: Option<u32>,
    image: String,
    image_size: Option<usize>,
    description: Option<String>,
    summary: Option<String>,
    version: Option<String>,
    git_identity: Option<String>,
    build_time: Option<u64>,
    extf_image_size: Option<usize>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FirmwareSummary {
    pub board_id: u32,
    pub board_revision: Option<u32>,
    pub magic: Option<String>,
    pub summary: Option<String>,
    pub description: Option<String>,
    pub version: Option<String>,
    pub git_identity: Option<String>,
    /// Unix seconds.
    pub build_time: Option<u64>,
    pub image_size: usize,
}

#[derive(Debug, Clone)]
pub struct Firmware {
    pub summary: FirmwareSummary,
    /// Binary padded with 0xFF to a multiple of 4 (bootloader programs whole words).
    pub image: Vec<u8>,
}

impl Firmware {
    pub fn load(path: &Path) -> Result<Self, FlashError> {
        let bytes = std::fs::read(path).map_err(|e| FlashError::Firmware(format!("cannot read {}: {e}", path.display())))?;
        Self::parse(&bytes)
    }

    pub fn parse(bytes: &[u8]) -> Result<Self, FlashError> {
        let j: PackageJson = serde_json::from_slice(bytes)
            .map_err(|e| FlashError::Firmware(format!("not a valid .apj/.px4 firmware file ({e})")))?;
        if let Some(m) = &j.magic {
            if !(m.starts_with("APJFW") || m.starts_with("PX4FW")) {
                return Err(FlashError::Firmware(format!("unknown firmware magic '{m}'")));
            }
        }
        if j.extf_image_size.unwrap_or(0) > 0 {
            return Err(FlashError::Unsupported("firmware uses external flash (extf_image); not supported yet".into()));
        }

        let b64: String = j.image.chars().filter(|c| !c.is_whitespace()).collect();
        let compressed = base64::engine::general_purpose::STANDARD
            .decode(b64)
            .map_err(|e| FlashError::Firmware(format!("image is not valid base64 ({e})")))?;
        let mut image = Vec::new();
        ZlibDecoder::new(&compressed[..])
            .take(MAX_IMAGE as u64 + 1)
            .read_to_end(&mut image)
            .map_err(|e| FlashError::Firmware(format!("image failed to decompress ({e})")))?;
        if image.len() > MAX_IMAGE {
            return Err(FlashError::Firmware("image is implausibly large".into()));
        }
        if image.is_empty() {
            return Err(FlashError::Firmware("image is empty".into()));
        }
        if let Some(sz) = j.image_size {
            if sz != image.len() {
                return Err(FlashError::Firmware(format!(
                    "file is corrupt: header says {sz} bytes, decoded {} bytes",
                    image.len()
                )));
            }
        }
        let image_size = image.len();
        while image.len() % 4 != 0 {
            image.push(0xFF);
        }

        Ok(Self {
            summary: FirmwareSummary {
                board_id: j.board_id,
                board_revision: j.board_revision,
                magic: j.magic,
                summary: j.summary,
                description: j.description,
                version: j.version,
                git_identity: j.git_identity,
                build_time: j.build_time,
                image_size,
            },
            image,
        })
    }

    pub fn board_id(&self) -> u32 {
        self.summary.board_id
    }

    /// The CRC the bootloader must report after programming a flash of `flash_size` bytes.
    pub fn expected_crc(&self, flash_size: u32) -> u32 {
        bootloader_crc(&self.image, flash_size as usize)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use flate2::write::ZlibEncoder;
    use flate2::Compression;
    use std::io::Write;

    pub fn make_apj(board_id: u32, image: &[u8], image_size: Option<usize>) -> Vec<u8> {
        let mut enc = ZlibEncoder::new(Vec::new(), Compression::default());
        enc.write_all(image).unwrap();
        let b64 = base64::engine::general_purpose::STANDARD.encode(enc.finish().unwrap());
        serde_json::json!({
            "magic": "APJFWv1",
            "board_id": board_id,
            "board_revision": 0,
            "image": b64,
            "image_size": image_size.unwrap_or(image.len()),
            "summary": "CubeOrange",
            "version": "4.5.7",
            "git_identity": "abc1234",
            "build_time": 1_700_000_000u64
        })
        .to_string()
        .into_bytes()
    }

    #[test]
    fn parses_and_pads() {
        let fw = Firmware::parse(&make_apj(140, &[1, 2, 3, 4, 5], None)).unwrap();
        assert_eq!(fw.board_id(), 140);
        assert_eq!(fw.summary.image_size, 5);
        assert_eq!(fw.image, vec![1, 2, 3, 4, 5, 0xFF, 0xFF, 0xFF]);
        assert_eq!(fw.summary.version.as_deref(), Some("4.5.7"));
    }

    #[test]
    fn rejects_size_mismatch() {
        let e = Firmware::parse(&make_apj(9, &[1, 2, 3, 4], Some(8))).unwrap_err();
        assert!(e.to_string().contains("corrupt"), "{e}");
    }

    #[test]
    fn rejects_non_firmware() {
        assert!(Firmware::parse(b"{\"foo\":1}").is_err());
        assert!(Firmware::parse(b"\x7fELF....").is_err());
    }

    #[test]
    fn rejects_extf() {
        let mut v: serde_json::Value = serde_json::from_slice(&make_apj(9, &[0; 8], None)).unwrap();
        v["extf_image_size"] = 1024.into();
        let e = Firmware::parse(v.to_string().as_bytes()).unwrap_err();
        assert!(matches!(e, FlashError::Unsupported(_)));
    }
}
