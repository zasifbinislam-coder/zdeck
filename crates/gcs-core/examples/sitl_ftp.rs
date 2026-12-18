//! MAVFTP against ArduPilot SITL: list, upload, download byte-exact, delete, errors.
//!
//!   arducopter --model quad --speedup 1 -I1 ... --serial0 udpclient:127.0.0.1:14560   (run from a scratch dir)
//!   GCS_BIND=0.0.0.0:14560 cargo run -p gcs-core --example sitl_ftp
use gcs_core::core::session::{MavlinkBackend, OpenOptions, VehicleBackend};
use gcs_core::core::telemetry::StreamProfile;
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::param::ParamMetaDb;
use std::sync::Arc;
use std::thread::sleep;
use std::time::{Duration, Instant};

fn main() {
    let bind = std::env::var("GCS_BIND").unwrap_or_else(|_| "0.0.0.0:14550".into());
    let opts = OpenOptions { meta: Arc::new(ParamMetaDb::default()), profile: StreamProfile::Normal, record_dir: None, vehicle_id: None };
    let s = MavlinkBackend.open(&TransportConfig::Udp { bind }, opts).expect("open");
    let end = Instant::now() + Duration::from_secs(40);
    while !s.link.state().vehicle_alive() && Instant::now() < end {
        sleep(Duration::from_millis(100));
    }
    let ftp = s.ftp.clone().expect("mavlink session has ftp");
    let mut fails = 0;
    let mut check = |name: &str, ok: bool, detail: String| {
        println!("[{}] {name} — {detail}", if ok { "PASS" } else { "FAIL" });
        if !ok {
            fails += 1;
        }
    };

    let root = ftp.list("/");
    check("list /", root.is_ok(), format!("{:?}", root.as_ref().map(|v| v.iter().map(|e| format!("{}{}", e.name, if e.is_dir { "/" } else { "" })).collect::<Vec<_>>())));
    let sys = ftp.list("@SYS");
    check("list @SYS", sys.is_ok(), format!("{} entries", sys.as_ref().map(|v| v.len()).unwrap_or(0)));

    // a pseudo-random payload: several hundred chunks, not a multiple of the chunk size
    let data: Vec<u8> = (0..70_001u32).map(|i| (i.wrapping_mul(2654435761) >> 13) as u8).collect();
    let _ = ftp.mkdir("/APM");
    let _ = ftp.mkdir("/APM/gcs_test");
    let t = Instant::now();
    let up = ftp.write("/APM/gcs_test/blob.bin", &data);
    check("upload 70 kB", up.is_ok(), format!("{:?} in {:?}", up, t.elapsed()));
    let l = ftp.list("/APM/gcs_test");
    let listed = l.as_ref().ok().and_then(|v| v.iter().find(|e| e.name == "blob.bin").map(|e| e.size));
    check("uploaded file is listed with its size", listed == Some(data.len() as u32), format!("{:?}", listed));
    let t = Instant::now();
    let back = ftp.read("/APM/gcs_test/blob.bin");
    check("download is byte-exact", back.as_ref().ok() == Some(&data), format!("{} bytes in {:?}", back.as_ref().map(|b| b.len()).unwrap_or(0), t.elapsed()));
    let e = ftp.read("/APM/gcs_test/missing.bin");
    check("missing file gives a readable error", e.as_ref().err().is_some_and(|m| m.contains("not found")), format!("{:?}", e.err()));
    let d = ftp.remove("/APM/gcs_test/blob.bin");
    check("delete", d.is_ok(), format!("{:?}", d));
    let l = ftp.list("/APM/gcs_test");
    check("file is gone", l.as_ref().is_ok_and(|v| !v.iter().any(|e| e.name == "blob.bin")), format!("{:?}", l.map(|v| v.len())));
    let _ = ftp.rmdir("/APM/gcs_test");
    let big = ftp.read("@PARAM/param.pck");
    check("read @PARAM/param.pck", big.as_ref().is_ok_and(|b| b.len() > 100), format!("{:?}", big.map(|b| b.len())));
    println!("{}", if fails == 0 { "ALL PASS" } else { "FAILURES" });
    std::process::exit(if fails == 0 { 0 } else { 1 });
}
