//! DroneCAN (MAVCAN) against ArduPilot SITL: node discovery, GetNodeInfo (multi-frame, CRC-checked),
//! parameters and restart on a node, switching it off again.
//!
//! The SITL needs a DroneCAN driver on CAN bus 1 (`CAN_P1_DRIVER` = 1, `CAN_D1_PROTOCOL` = 1, then
//! reboot); with only the autopilot on the bus, its own node (id 10 by default) is the one we talk
//! to. Start an `AP_Periph` SITL on the same bus to see a second node.
//!
//!   arducopter --model quad --speedup 1 -I1 ... --serial0 udpclient:127.0.0.1:14560   (run from a scratch dir)
//!   GCS_BIND=0.0.0.0:14560 cargo run -p gcs-core --example sitl_dronecan
//!
//! `NODE=<id>` picks which node gets the parameter/restart checks (default: the first other than
//! the autopilot, else the autopilot).
use gcs_core::core::session::{MavlinkBackend, OpenOptions, VehicleBackend};
use gcs_core::core::telemetry::StreamProfile;
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::dronecan::dsdl::ParamValue;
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
    let can = s.dronecan.clone().expect("mavlink session has dronecan");
    let mut fails = 0;
    let mut check = |name: &str, ok: bool, detail: String| {
        println!("[{}] {name} — {detail}", if ok { "PASS" } else { "FAIL" });
        if !ok {
            fails += 1;
        }
    };

    check("vehicle found", s.link.state().vehicle_alive(), String::new());
    check("bus 3 is refused", can.set_enabled(true, 3).is_err(), String::new());
    check("enable bus 1", can.set_enabled(true, 1).is_ok(), String::new());

    // The autopilot's own node broadcasts NodeStatus every second.
    // `EXPECT_NODES=2` waits for an AP_Periph to join as well (it first asks the autopilot for a node id).
    let expect: usize = std::env::var("EXPECT_NODES").ok().and_then(|v| v.parse().ok()).unwrap_or(1);
    let end = Instant::now() + Duration::from_secs(if expect > 1 { 40 } else { 15 });
    let mut snap = can.snapshot();
    while snap.nodes.iter().filter(|n| n.info.is_some()).count() < expect && Instant::now() < end {
        sleep(Duration::from_millis(200));
        snap = can.snapshot();
    }
    check("frames arrive through CAN_FORWARD", snap.frames > 0, format!("{} frames", snap.frames));
    check("expected nodes show up", snap.nodes.len() >= expect, format!("{:?}", snap.nodes.iter().map(|n| n.id).collect::<Vec<_>>()));
    for n in &snap.nodes {
        println!("      node {} fd={} online={} uptime={}s health={} mode={} info={:?}", n.id, n.fd, n.online, n.status.uptime_sec, n.status.health, n.status.mode, n.info.as_ref().map(|i| (&i.name, i.sw_major, i.sw_minor, i.has_vcs_commit().then_some(i.vcs_commit))));
    }
    let with_info = snap.nodes.iter().find(|n| n.info.is_some());
    check("GetNodeInfo answered (multi-frame, CRC ok)", with_info.is_some_and(|n| !n.info.as_ref().unwrap().name.is_empty()), format!("{:?}", with_info.map(|n| n.info.as_ref().unwrap().name.clone())));
    check("our node id does not clash", snap.nodes.iter().all(|n| n.id != snap.node_id), format!("ours {}", snap.node_id));

    let want = std::env::var("NODE").ok().and_then(|v| v.parse::<u8>().ok());
    let target = want.or_else(|| snap.nodes.iter().map(|n| n.id).max());

    // Firmware update probe: FW_UPDATE=<image.bin> NODE=<id>. Offers the file to that node (see
    // tools/fake_bootloader.py, a pydronecan node that pulls it) and prints the outcome, then stops.
    if let (Ok(path), Some(node)) = (std::env::var("FW_UPDATE"), target) {
        let image = std::fs::read(&path).expect("read FW_UPDATE file");
        println!("FW update of node {node}: {} bytes", image.len());
        let started = Instant::now();
        let progress = can.clone();
        let watcher = std::thread::spawn(move || {
            let mut last = String::new();
            for _ in 0..600 {
                if let Some(u) = progress.snapshot().update {
                    let line = format!("{} {}/{}", u.phase, u.sent, u.total);
                    if line != last {
                        println!("  update: {line}");
                        last = line;
                    }
                    if u.phase == "done" || u.phase == "failed" {
                        break;
                    }
                }
                sleep(Duration::from_millis(500));
            }
        });
        let r = can.update_firmware(node, image);
        let _ = watcher.join();
        println!("FW update result after {:.1}s: {r:?}", started.elapsed().as_secs_f32());
        std::process::exit(if r.is_ok() { 0 } else { 1 });
    }
    if let Some(node) = target {
        let info = can.fetch_info(node);
        check("fetch_info on demand", info.is_ok(), format!("{:?}", info.map(|i| i.name)));
        // Not every node serves parameters (ArduPilot's own node does not): report, and run the
        // write/save/restart checks only when it does.
        match can.param_by_index(node, 0) {
            Ok(Some(first)) => {
                let all = can.param_list(node);
                check("list parameters", all.as_ref().is_ok_and(|v| !v.is_empty()), format!("{:?}", all.as_ref().map(|v| v.len())));
                let all = all.unwrap_or_default();
                // Persistence probe: PARAM=<name> [WRITE=<value>] [RESTART=1]. Prints the value, optionally
                // writes it and restarts the node, prints it again, then stops (no other checks).
                if let Ok(name) = std::env::var("PARAM") {
                    let cur = can.param_get(node, &name);
                    println!("EEPROM {name} = {:?}", cur.as_ref().map(|n| n.value.clone()));
                    if let (Ok(w), Ok(c)) = (std::env::var("WRITE"), cur.as_ref()) {
                        let v = match c.value {
                            ParamValue::Int(_) => ParamValue::Int(w.parse().expect("WRITE must be an integer")),
                            ParamValue::Real(_) => ParamValue::Real(w.parse().expect("WRITE must be a number")),
                            _ => panic!("PARAM is not numeric"),
                        };
                        let r = can.param_set(node, &name, &v);
                        println!("EEPROM wrote {name} = {:?}", r.map(|n| n.value));
                    }
                    if std::env::var("RESTART").is_ok() {
                        println!("EEPROM restart: {:?}", can.restart(node));
                        let end = Instant::now() + Duration::from_secs(60);
                        while Instant::now() < end {
                            sleep(Duration::from_millis(500));
                            if let Ok(n) = can.param_get(node, &name) {
                                println!("EEPROM after restart {name} = {:?}", n.value);
                                break;
                            }
                        }
                    }
                    std::process::exit(0);
                }
                let p = all.iter().find(|p| matches!(p.value, ParamValue::Int(_) | ParamValue::Real(_))).unwrap_or(&first).clone();
                let back = can.param_get(node, &p.name);
                check("read a parameter by name", back.as_ref().is_ok_and(|b| b.value == p.value), format!("{} = {:?}", p.name, back.map(|b| b.value)));
                let changed = match &p.value {
                    ParamValue::Int(v) => ParamValue::Int(v + 1),
                    ParamValue::Real(v) => ParamValue::Real(v + 1.0),
                    other => other.clone(),
                };
                let set = can.param_set(node, &p.name, &changed);
                check("write it", set.as_ref().is_ok_and(|n| n.value == changed), format!("{:?}", set.map(|n| n.value)));
                let restore = can.param_set(node, &p.name, &p.value);
                check("restore it", restore.as_ref().is_ok_and(|n| n.value == p.value), format!("{:?}", restore.map(|n| n.value)));
                check("save to flash", can.save_params(node).is_ok(), String::new());
                // Restart only a peripheral, never the autopilot's own node. AP_Periph reboots on the spot
                // and sends no answer. It also saves every write at once (set_and_save_ifchanged), so a
                // changed value cannot show the reboot. The harness checks what it can see: the request is
                // accepted, and the node answers again afterwards. That the node really rebooted exactly
                // once is read from the AP_Periph log (one "RestartNode" line, then a fresh boot).
                if node != 10 {
                    check("restart request sent (AP_Periph reboots without answering)", can.restart(node).is_ok(), String::new());
                    let end = Instant::now() + Duration::from_secs(60);
                    let mut now = None;
                    while Instant::now() < end {
                        sleep(Duration::from_millis(500));
                        if let Ok(n) = can.param_get(node, &p.name) {
                            now = Some(n.value);
                            break;
                        }
                    }
                    check("node answers again after the restart", now.as_ref() == Some(&p.value), format!("{:?}", now));

                    // EEPROM persistence: change a harmless integer, restart, read it back, restore.
                    // `PERSIST_PARAM` picks the parameter (default RNGFND1_MAX_CM, which AP_Periph SITL has).
                    let pname = std::env::var("PERSIST_PARAM").unwrap_or_else(|_| "RNGFND1_MAX_CM".into());
                    if let Some(orig) = all.iter().find(|q| q.name == pname).map(|q| q.value.clone()).filter(|v| matches!(v, ParamValue::Int(_))) {
                        let ParamValue::Int(o) = orig else { unreachable!() };
                        let changed = ParamValue::Int(if o == 4242 { 4243 } else { 4242 });
                        // Right after a reboot the node may still be getting a node id: retry the first read.
                        let read = |want: Option<&ParamValue>| {
                            let end = Instant::now() + Duration::from_secs(60);
                            let mut last = None;
                            while Instant::now() < end {
                                if let Ok(n) = can.param_get(node, &pname) {
                                    last = Some(n.value);
                                    if want.is_none() || last.as_ref() == want {
                                        break;
                                    }
                                }
                                sleep(Duration::from_millis(500));
                            }
                            last
                        };
                        let w = can.param_set(node, &pname, &changed);
                        check("persist: write a value", w.as_ref().is_ok_and(|n| n.value == changed), format!("{pname} {:?}", w.map(|n| n.value)));
                        let _ = can.save_params(node);
                        check("persist: restart", can.restart(node).is_ok(), String::new());
                        sleep(Duration::from_secs(2));
                        let after = read(Some(&changed));
                        check("persist: value survives the restart (EEPROM)", after.as_ref() == Some(&changed), format!("{:?}", after));
                        let _ = can.param_set(node, &pname, &ParamValue::Int(o));
                        let _ = can.save_params(node);
                        let back = read(Some(&ParamValue::Int(o)));
                        check("persist: original restored", back == Some(ParamValue::Int(o)), format!("{:?}", back));
                    } else {
                        println!("[SKIP] persistence check: node {node} has no integer parameter {pname}");
                    }
                }
            }
            Ok(None) => println!("[SKIP] node {node} has no parameters"),
            Err(e) => println!("[SKIP] node {node} does not serve parameters ({e})"),
        }
    }

    check("disable", can.set_enabled(false, 1).is_ok(), String::new());
    let before = can.snapshot().frames;
    sleep(Duration::from_secs(8)); // forwarding ends on its own too
    let _ = before;
    check("requests refused while off", can.fetch_info(10).is_err(), String::new());
    println!("{}", if fails == 0 { "ALL PASS" } else { "FAILURES" });
    std::process::exit(if fails == 0 { 0 } else { 1 });
}
