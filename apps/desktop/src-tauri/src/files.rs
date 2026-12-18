//! File access for paths that come from the file dialog. On desktop they are filesystem paths;
//! on Android the system picker returns `content://` URIs, which only the ContentResolver can
//! open, and on iOS picks are security-scoped URLs (both via the gcs-android plugin).
use std::path::Path;

/// Android `content://` URIs and every path on iOS need the plugin: iOS picker/save results are
/// security-scoped URLs that only `startAccessingSecurityScopedResource` can open.
fn is_uri(path: &str) -> bool {
    path.starts_with("content://") || cfg!(target_os = "ios")
}

pub fn read(path: &str) -> Result<Vec<u8>, String> {
    #[cfg(mobile)]
    if is_uri(path) {
        return crate::mobile::read_uri(path).map(|(b, _)| b).map_err(|e| e.to_string());
    }
    let _ = is_uri;
    std::fs::read(path).map_err(|e| format!("cannot read {path}: {e}"))
}

pub fn read_text(path: &str) -> Result<String, String> {
    String::from_utf8(read(path)?).map_err(|_| "the file is not text (wrong file picked?)".to_string())
}

/// Writes the whole file. Filesystem paths use write-then-rename so a crash never leaves a
/// truncated file; content URIs are written in place (the provider owns the storage).
pub fn write(path: &str, data: &[u8]) -> Result<(), String> {
    #[cfg(mobile)]
    if is_uri(path) {
        return crate::mobile::write_uri(path, data).map_err(|e| e.to_string());
    }
    let tmp = Path::new(path).with_extension("tmp");
    std::fs::write(&tmp, data).map_err(|e| format!("cannot write {path}: {e}"))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("cannot write {path}: {e}"))
}

/// The file name the user sees ("vehicle.params"), for picking a format by extension.
/// For a content URI that is the provider's display name, not the URI's last segment.
pub fn display_name(path: &str) -> String {
    #[cfg(mobile)]
    if is_uri(path) {
        if let Ok(Some(n)) = crate::mobile::uri_name(path) {
            return n;
        }
    }
    Path::new(path).file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| path.to_string())
}
