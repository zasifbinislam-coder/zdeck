//! A tiny fake ArduCopter for UI testing when SITL isn't available (e.g. the Android emulator).
//! It is NOT a flight simulator: positions move in straight lines at fixed speed.
//!
//! Run: `cargo run -p gcs-core --example mock_vehicle -- [udpout:127.0.0.1:14550]`
//! Android emulator: first `adb emu redir add udp:14550:14550`, then run with the default target.
//!
//! Speaks: HEARTBEAT, SYS_STATUS, GPS_RAW_INT, GLOBAL_POSITION_INT, ATTITUDE, VFR_HUD,
//! EKF_STATUS_REPORT, HOME_POSITION, PARAM_* (a handful), mission upload/download, and
//! COMMAND_LONG/INT for arm, mode, takeoff, RTL, land, reposition, pause.
use mavlink::ardupilotmega::*;
use mavlink::{MavConnection, MavHeader, MavlinkVersion};
use std::f64::consts::PI;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const HOME: (f64, f64) = (23.8103, 90.4125); // Dhaka
const SPEED: f64 = 8.0; // m/s horizontal
const CLIMB: f32 = 2.5; // m/s vertical

// ArduCopter custom modes
const STABILIZE: u32 = 0;
const AUTO: u32 = 3;
const GUIDED: u32 = 4;
const LOITER: u32 = 5;
const RTL: u32 = 6;
const LAND: u32 = 9;

struct Sim {
    lat: f64,
    lon: f64,
    alt: f32,
    hdg: f32,
    gs: f32,
    armed: bool,
    mode: u32,
    target: Option<(f64, f64, f32)>,
    mission: Vec<MISSION_ITEM_INT_DATA>,
    fence: Vec<MISSION_ITEM_INT_DATA>,
    rally: Vec<MISSION_ITEM_INT_DATA>,
    wp: usize,
    upload_expect: u16,
    battery: f32,
    params: Vec<(&'static str, f32)>,
    pending_text: Vec<String>,
    /// PID_TUNING interval requested by the GCS (0 = off).
    pid_hz: f32,
    shell_line: String,
    /// Fake rate-loop state for PID_TUNING: achieved value per axis.
    pid_ach: [f32; 4],
}

impl Sim {
    fn new() -> Self {
        Self {
            lat: HOME.0,
            lon: HOME.1,
            alt: 0.0,
            hdg: 0.0,
            gs: 0.0,
            armed: false,
            mode: STABILIZE,
            target: None,
            mission: Vec::new(),
            fence: Vec::new(),
            rally: Vec::new(),
            wp: 0,
            upload_expect: 0,
            battery: 100.0,
            params: vec![
                ("FRAME_CLASS", 1.0),
                ("FRAME_TYPE", 1.0),
                ("BATT_CAPACITY", 5200.0),
                ("BATT_MONITOR", 4.0),
                ("WPNAV_SPEED", 800.0),
                ("RTL_ALT", 1500.0),
                ("FLTMODE1", 5.0),
                ("FLTMODE6", 6.0),
                ("ARMING_SKIPCHK", 0.0),
                ("GCS_PID_MASK", 5.0),
                ("FLTMODE2", 0.0),
                ("ATC_RAT_RLL_P", 0.135),
                ("ATC_RAT_RLL_I", 0.135),
                ("ATC_RAT_RLL_D", 0.0036),
                ("ATC_RAT_RLL_FF", 0.0),
                ("ATC_ANG_RLL_P", 4.5),
                ("ATC_RAT_PIT_P", 0.135),
                ("ATC_RAT_PIT_I", 0.135),
                ("ATC_RAT_PIT_D", 0.0036),
                ("ATC_ANG_PIT_P", 4.5),
                ("ATC_RAT_YAW_P", 0.18),
                ("ATC_RAT_YAW_I", 0.018),
                ("ATC_ANG_YAW_P", 4.5),
                ("PSC_ACCZ_P", 0.5),
                ("PSC_ACCZ_I", 1.0),
                ("MOT_THST_HOVER", 0.35),
                ("WPNAV_SPEED_UP", 250.0),
                ("BATT_CAPACITY2", 0.0),
                ("BATT_LOW_VOLT", 10.5),
                ("BATT_CRT_VOLT", 10.0),
                ("BATT_FS_LOW_ACT", 2.0),
                ("FS_THR_ENABLE", 1.0),
                ("FS_THR_VALUE", 975.0),
                ("FS_GCS_ENABLE", 0.0),
                ("FENCE_ENABLE", 0.0),
                ("FENCE_ALT_MAX", 100.0),
                ("SERVO1_FUNCTION", 33.0),
                ("SERVO1_MIN", 1100.0),
                ("SERVO1_MAX", 1900.0),
                ("SERIAL1_PROTOCOL", 2.0),
                ("SERIAL1_BAUD", 57.0),
                ("RC7_OPTION", 0.0),
                ("MNT1_TYPE", 0.0),
                ("INS_ACCOFFS_X", 0.0), ("INS_ACCOFFS_Y", 0.0), ("INS_ACCOFFS_Z", 0.0),
                ("INS_ACCSCAL_X", 1.0), ("INS_ACCSCAL_Y", 1.0), ("INS_ACCSCAL_Z", 1.0),
                ("COMPASS_DEV_ID", 97539.0), ("COMPASS_OFS_X", 700.0), ("COMPASS_OFS_Y", 100.0), ("COMPASS_OFS_Z", 0.0),
                ("RC1_MIN", 1100.0), ("RC1_MAX", 1900.0), ("RC1_TRIM", 1500.0),
                ("RC2_MIN", 1100.0), ("RC2_MAX", 1900.0), ("RC2_TRIM", 1500.0),
                ("RC3_MIN", 1100.0), ("RC3_MAX", 1900.0), ("RC3_TRIM", 1500.0),
                ("RC4_MIN", 1100.0), ("RC4_MAX", 1900.0), ("RC4_TRIM", 1500.0),
                ("AHRS_TRIM_X", 0.0), ("AHRS_TRIM_Y", 0.0),
            ],
            pending_text: vec!["ArduCopter V4.6.3 (mock)".into()],
            pid_hz: 0.0,
            shell_line: String::new(),
            pid_ach: [0.0; 4],
        }
    }

    fn step(&mut self, dt: f32) {
        if !self.armed {
            self.gs = 0.0;
            return;
        }
        self.battery = (self.battery - dt * 0.05).max(0.0);
        // Pick the current goal for the mode.
        let goal = match self.mode {
            RTL => Some((HOME.0, HOME.1, if dist_m(self.lat, self.lon, HOME.0, HOME.1) < 1.0 { 0.0 } else { self.alt.max(15.0) })),
            LAND => Some((self.lat, self.lon, 0.0)),
            AUTO => self.auto_goal(),
            GUIDED | LOITER => self.target,
            _ => None,
        };
        let Some((tl, tn, ta)) = goal else {
            self.gs = 0.0;
            return;
        };
        let d = dist_m(self.lat, self.lon, tl, tn);
        let step = SPEED * dt as f64;
        if d > 0.5 {
            let f = (step / d).min(1.0);
            self.hdg = bearing(self.lat, self.lon, tl, tn);
            self.lat += (tl - self.lat) * f;
            self.lon += (tn - self.lon) * f;
            self.gs = SPEED.min(d / dt as f64) as f32;
        } else {
            self.gs = 0.0;
        }
        let dz = ta - self.alt;
        self.alt += dz.clamp(-CLIMB * dt, CLIMB * dt);
        if self.mode == AUTO && d < 1.0 && dz.abs() < 0.3 {
            self.wp += 1;
        }
        // Landed: disarm.
        if matches!(self.mode, LAND | RTL) && self.alt < 0.05 && d < 1.0 {
            self.alt = 0.0;
            self.armed = false;
            self.pending_text.push("Disarming motors".into());
        }
    }

    fn auto_goal(&mut self) -> Option<(f64, f64, f32)> {
        while let Some(it) = self.mission.get(self.wp) {
            match it.command {
                MavCmd::MAV_CMD_NAV_TAKEOFF => return Some((self.lat, self.lon, it.z)),
                MavCmd::MAV_CMD_NAV_WAYPOINT | MavCmd::MAV_CMD_NAV_LOITER_UNLIM if it.x != 0 => {
                    return Some((it.x as f64 / 1e7, it.y as f64 / 1e7, it.z))
                }
                MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                    self.mode = RTL;
                    return None;
                }
                MavCmd::MAV_CMD_NAV_LAND => {
                    self.mode = LAND;
                    return None;
                }
                _ => self.wp += 1, // home item / DO_* commands: skip
            }
        }
        self.mode = LOITER; // mission finished
        self.target = Some((self.lat, self.lon, self.alt));
        None
    }
}

fn dist_m(a: f64, b: f64, c: f64, d: f64) -> f64 {
    let dn = (c - a) * 111_320.0;
    let de = (d - b) * 111_320.0 * (a * PI / 180.0).cos();
    (dn * dn + de * de).sqrt()
}

fn bearing(a: f64, b: f64, c: f64, d: f64) -> f32 {
    let dn = c - a;
    let de = (d - b) * (a * PI / 180.0).cos();
    ((de.atan2(dn) * 180.0 / PI + 360.0) % 360.0) as f32
}

fn param_id(s: &str) -> [u8; 16] {
    let mut id = [0u8; 16];
    id[..s.len().min(16)].copy_from_slice(&s.as_bytes()[..s.len().min(16)]);
    id
}

fn id_str(id: &[u8; 16]) -> String {
    String::from_utf8_lossy(id).trim_end_matches('\0').to_string()
}

fn text50(s: &str) -> [u8; 50] {
    let mut t = [0u8; 50];
    t[..s.len().min(50)].copy_from_slice(&s.as_bytes()[..s.len().min(50)]);
    t
}

/// Increments per LOG_REQUEST_DATA so an older stream stops when a newer request arrives.
static LOG_GEN: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
const LOG_SIZES: [u32; 2] = [20_000, 300_000];

type Conn = Arc<Box<dyn MavConnection<MavMessage> + Send + Sync>>;

fn main() {
    let addr = std::env::args().nth(1).unwrap_or_else(|| "udpout:127.0.0.1:14550".into());
    let mut c = mavlink::connect::<MavMessage>(&addr).expect("open link");
    c.set_protocol_version(MavlinkVersion::V2);
    let conn: Conn = Arc::new(c);
    let sim = Arc::new(Mutex::new(Sim::new()));
    println!("mock ArduCopter on {addr} (home {:.4},{:.4})", HOME.0, HOME.1);

    let (c2, s2) = (conn.clone(), sim.clone());
    std::thread::spawn(move || loop {
        match c2.recv() {
            Ok((h, m)) => handle(&c2, &s2, h, m),
            Err(mavlink::error::MessageReadError::Io(e)) if e.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(_) => std::thread::sleep(Duration::from_millis(10)),
        }
    });

    let hdr = MavHeader { system_id: 1, component_id: 1, sequence: 0 };
    let start = Instant::now();
    let mut tick = 0u64;
    let dt = 0.1f32;
    loop {
        std::thread::sleep(Duration::from_millis(100));
        tick += 1;
        let mut s = sim.lock().unwrap();
        s.step(dt);
        let send = |m: MavMessage| {
            let _ = conn.send(&hdr, &m);
        };
        let lat = (s.lat * 1e7) as i32;
        let lon = (s.lon * 1e7) as i32;
        let (vn, ve) = {
            let r = s.hdg as f64 * PI / 180.0;
            ((r.cos() * s.gs as f64 * 100.0) as i16, (r.sin() * s.gs as f64 * 100.0) as i16)
        };
        send(MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            time_boot_ms: start.elapsed().as_millis() as u32,
            lat,
            lon,
            alt: ((10.0 + s.alt) * 1000.0) as i32,
            relative_alt: (s.alt * 1000.0) as i32,
            vx: vn,
            vy: ve,
            vz: 0,
            hdg: (s.hdg * 100.0) as u16,
        }));
        let wobble = (start.elapsed().as_secs_f32() * 0.7).sin() * 0.03;
        send(MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: start.elapsed().as_millis() as u32,
            roll: wobble,
            pitch: -s.gs / 60.0,
            yaw: s.hdg.to_radians(),
            ..Default::default()
        }));
        send(MavMessage::VFR_HUD(VFR_HUD_DATA {
            airspeed: s.gs,
            groundspeed: s.gs,
            heading: s.hdg as i16,
            throttle: if s.armed { 45 } else { 0 },
            alt: 10.0 + s.alt,
            climb: 0.0,
        }));
        // Fake transmitter: sticks sweep slowly so the RC calibration bars move. Roll/pitch/yaw are
        // centred sine sweeps, throttle a slow ramp, channels 5/6 flip like switches, 7-8 stay centred.
        {
            let t = start.elapsed().as_secs_f32();
            let sweep = |f: f32, ph: f32| (1500.0 + 500.0 * (t * f + ph).sin()) as u16;
            send(MavMessage::RC_CHANNELS(RC_CHANNELS_DATA {
                time_boot_ms: start.elapsed().as_millis() as u32,
                chan1_raw: sweep(0.9, 0.0),
                chan2_raw: sweep(0.7, 1.0),
                chan3_raw: (1000.0 + 1000.0 * (0.5 + 0.5 * (t * 0.4).sin())) as u16,
                chan4_raw: sweep(1.1, 2.0),
                chan5_raw: if (t as u32) % 4 < 2 { 1000 } else { 2000 },
                chan6_raw: if (t as u32) % 6 < 3 { 1000 } else { 1500 },
                chan7_raw: 1500,
                chan8_raw: 1500,
                chancount: 8,
                rssi: 200,
                ..Default::default()
            }));
        }
        if tick % 2 == 0 {
            send(MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
                lat,
                lon,
                alt: ((10.0 + s.alt) * 1000.0) as i32,
                eph: 80,
                epv: 120,
                satellites_visible: 16,
                ..Default::default()
            }));
        }
        if s.pid_hz > 0.0 {
            let mask = s.params.iter().find(|p| p.0 == "GCS_PID_MASK").map(|p| p.1 as u32).unwrap_or(0);
            let t = start.elapsed().as_secs_f32();
            for (k, axis) in [PidTuningAxis::PID_TUNING_ROLL, PidTuningAxis::PID_TUNING_PITCH, PidTuningAxis::PID_TUNING_YAW, PidTuningAxis::PID_TUNING_ACCZ].into_iter().enumerate() {
                if mask & (1 << k) == 0 {
                    continue;
                }
                let want = 40.0 * (t * (0.8 + k as f32 * 0.3)).sin();
                // First-order lag; a higher P gain makes it follow faster.
                let gain = s.params.iter().find(|p| p.0 == ["ATC_RAT_RLL_P", "ATC_RAT_PIT_P", "ATC_RAT_YAW_P", "PSC_ACCZ_P"][k]).map(|p| p.1).unwrap_or(0.2);
                let a = (gain * 2.0).clamp(0.02, 0.9);
                s.pid_ach[k] += (want - s.pid_ach[k]) * a;
                send(MavMessage::PID_TUNING(PID_TUNING_DATA { desired: want, achieved: s.pid_ach[k], FF: 0.0, P: (want - s.pid_ach[k]) * gain, I: 0.01, D: 0.0, axis, ..Default::default() }));
            }
        }
        if tick % 10 == 0 {
            let custom = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
            let base = if s.armed { custom | MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED } else { custom };
            send(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: s.mode,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode: base,
                system_status: if s.armed { MavState::MAV_STATE_ACTIVE } else { MavState::MAV_STATE_STANDBY },
                mavlink_version: 3,
            }));
            // gyro|accel|mag|baro|gps|rc|ahrs|prearm: all present, enabled and healthy.
            let bits = MavSysStatusSensor::from_bits_truncate(1 | 2 | 4 | 8 | 0x20 | 0x1_0000 | 0x20_0000 | 0x1000_0000);
            send(MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                onboard_control_sensors_present: bits,
                onboard_control_sensors_enabled: bits,
                onboard_control_sensors_health: bits,
                voltage_battery: (14_800.0 + s.battery * 20.0) as u16,
                current_battery: if s.armed { 1200 } else { 50 },
                battery_remaining: s.battery as i8,
                ..Default::default()
            }));
            send(MavMessage::EKF_STATUS_REPORT(EKF_STATUS_REPORT_DATA {
                flags: EkfStatusFlags::from_bits_truncate(0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20 | 0x80 | 0x100),
                velocity_variance: 0.05,
                pos_horiz_variance: 0.05,
                pos_vert_variance: 0.05,
                compass_variance: 0.05,
                terrain_alt_variance: 0.0,
                ..Default::default()
            }));
            send(MavMessage::HOME_POSITION(HOME_POSITION_DATA {
                latitude: (HOME.0 * 1e7) as i32,
                longitude: (HOME.1 * 1e7) as i32,
                altitude: 10_000,
                ..Default::default()
            }));
            // Two fake ADS-B aircraft: one crossing west→east, one hovering near the drone's altitude.
            let t = start.elapsed().as_secs_f64();
            let cs = |n: &str| {
                let mut c = [0u8; 9];
                c[..n.len()].copy_from_slice(n.as_bytes());
                c
            };
            send(MavMessage::ADSB_VEHICLE(ADSB_VEHICLE_DATA {
                ICAO_address: 0xABC123,
                lat: (23.8125 * 1e7) as i32,
                lon: ((90.405 + t * 0.00005) * 1e7) as i32,
                altitude: 120_000,
                heading: 9000,
                hor_velocity: 5500,
                callsign: cs("BG147"),
                ..Default::default()
            }));
            send(MavMessage::ADSB_VEHICLE(ADSB_VEHICLE_DATA {
                ICAO_address: 0x00BEEF,
                lat: (23.8115 * 1e7) as i32,
                lon: (90.4150 * 1e7) as i32,
                altitude: 35_000,
                heading: 27000,
                hor_velocity: 1000,
                callsign: cs("HELI7"),
                ..Default::default()
            }));
            for t in std::mem::take(&mut s.pending_text) {
                send(MavMessage::STATUSTEXT(STATUSTEXT_DATA { severity: MavSeverity::MAV_SEVERITY_INFO, text: text50(&t), ..Default::default() }));
            }
        }
    }
}

fn handle(conn: &Conn, sim: &Arc<Mutex<Sim>>, from: MavHeader, msg: MavMessage) {
    let hdr = MavHeader { system_id: 1, component_id: 1, sequence: 0 };
    let send = |m: MavMessage| {
        let _ = conn.send(&hdr, &m);
    };
    let mut s = sim.lock().unwrap();
    let param = |s: &Sim, i: usize| {
        let (n, v) = s.params[i];
        MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_value: v,
            param_count: s.params.len() as u16,
            param_index: i as u16,
            param_id: param_id(n),
            param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
        })
    };
    match msg {
        MavMessage::PARAM_REQUEST_LIST(_) => {
            for i in 0..s.params.len() {
                send(param(&s, i));
            }
        }
        MavMessage::PARAM_REQUEST_READ(d) => {
            let name = id_str(&d.param_id);
            let i = if d.param_index >= 0 { Some(d.param_index as usize) } else { s.params.iter().position(|p| p.0 == name) };
            if let Some(i) = i.filter(|i| *i < s.params.len()) {
                send(param(&s, i));
            }
        }
        MavMessage::PARAM_SET(d) => {
            let name = id_str(&d.param_id);
            if let Some(i) = s.params.iter().position(|p| p.0 == name) {
                s.params[i].1 = d.param_value;
                send(param(&s, i));
            }
        }
        MavMessage::LOG_REQUEST_LIST(_) => {
            for (i, size) in LOG_SIZES.iter().enumerate() {
                send(MavMessage::LOG_ENTRY(LOG_ENTRY_DATA { id: i as u16 + 1, num_logs: LOG_SIZES.len() as u16, last_log_num: LOG_SIZES.len() as u16, time_utc: 1_731_300_000 + i as u32 * 3600, size: *size }));
            }
        }
        MavMessage::LOG_REQUEST_DATA(r) => {
            use std::sync::atomic::Ordering;
            let gen = LOG_GEN.fetch_add(1, Ordering::SeqCst) + 1;
            let conn = conn.clone();
            let size = LOG_SIZES.get(r.id as usize - 1).copied().unwrap_or(0);
            std::thread::spawn(move || {
                let hdr = MavHeader { system_id: 1, component_id: 1, sequence: 0 };
                let end = (r.ofs + r.count).min(size);
                let mut ofs = r.ofs;
                let mut n = 0u32;
                while ofs < end && LOG_GEN.load(Ordering::SeqCst) == gen {
                    let c = ((end - ofs) as usize).min(90);
                    let mut data = [0u8; 90];
                    for k in 0..c {
                        data[k] = ((ofs as usize + k).wrapping_mul(31) ^ ((ofs as usize + k) >> 7)) as u8;
                    }
                    let _ = conn.send(&hdr, &MavMessage::LOG_DATA(LOG_DATA_DATA { ofs, id: r.id, count: c as u8, data }));
                    ofs += c as u32;
                    n += 1;
                    if n % 10 == 0 {
                        std::thread::sleep(Duration::from_millis(1));
                    }
                }
            });
        }
        MavMessage::MISSION_REQUEST_LIST(d) => {
            let n = store(&mut s, d.mission_type).len() as u16;
            send(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA { count: n, target_system: from.system_id, target_component: from.component_id, mission_type: d.mission_type, ..Default::default() }));
        }
        MavMessage::MISSION_REQUEST_INT(d) => {
            if let Some(it) = store(&mut s, d.mission_type).get(d.seq as usize) {
                let mut it = it.clone();
                it.target_system = from.system_id;
                it.target_component = from.component_id;
                it.mission_type = d.mission_type;
                send(MavMessage::MISSION_ITEM_INT(it));
            }
        }
        MavMessage::MISSION_COUNT(d) => {
            store(&mut s, d.mission_type).clear();
            s.upload_expect = d.count;
            if d.count == 0 {
                send(mission_ack(from, d.mission_type));
            } else {
                send(mission_request(from, 0, d.mission_type));
            }
        }
        MavMessage::MISSION_ITEM_INT(d) => {
            let mt = d.mission_type;
            let expect = s.upload_expect;
            let st = store(&mut s, mt);
            if d.seq as usize == st.len() {
                st.push(d);
            }
            let n = st.len();
            if n as u16 >= expect {
                s.pending_text.push(format!("{mt:?} uploaded: {n} items"));
                send(mission_ack(from, mt));
            } else {
                send(mission_request(from, n as u16, mt));
            }
        }
        MavMessage::MISSION_CLEAR_ALL(d) => {
            store(&mut s, d.mission_type).clear();
            send(mission_ack(from, d.mission_type));
        }
        MavMessage::SERIAL_CONTROL(d) if d.device == SerialControlDev::SERIAL_CONTROL_DEV_SHELL && d.count > 0 => {
            s.shell_line.push_str(&String::from_utf8_lossy(&d.data[..d.count as usize]));
            while let Some(nl) = s.shell_line.find('\n') {
                let line: String = s.shell_line.drain(..=nl).collect();
                let cmd = line.trim();
                let out = match cmd {
                    "" => String::new(),
                    "ver" | "version" => "ArduCopter V4.6.3 (mock)\nChibiOS: mock\nBoard: MockFC\n".to_string(),
                    "free" => "Mem: 262144 total, 120000 free\n".to_string(),
                    "help" => "Commands: ver free help uptime\n".to_string(),
                    "uptime" => "up 1234 s\n".to_string(),
                    other => format!("nsh: {other}: command not found\n"),
                };
                let reply = format!("{out}nsh> ");
                for c in reply.as_bytes().chunks(70) {
                    let mut data = [0u8; 70];
                    data[..c.len()].copy_from_slice(c);
                    send(MavMessage::SERIAL_CONTROL(SERIAL_CONTROL_DATA {
                        device: SerialControlDev::SERIAL_CONTROL_DEV_SHELL,
                        flags: SerialControlFlag::SERIAL_CONTROL_FLAG_REPLY,
                        count: c.len() as u8,
                        data,
                        ..Default::default()
                    }));
                }
            }
        }
        MavMessage::MISSION_SET_CURRENT(d) => s.wp = d.seq as usize,
        MavMessage::SET_MODE(d) => set_mode(&mut s, d.custom_mode),
        MavMessage::COMMAND_LONG(d) => {
            let p = [d.param1, d.param2, d.param3, d.param4, d.param5, d.param6, d.param7];
            let r = command(&mut s, d.command, p, None);
            send(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command: d.command, result: r, ..Default::default() }));
        }
        MavMessage::COMMAND_INT(d) => {
            let p = [d.param1, d.param2, d.param3, d.param4, 0.0, 0.0, d.z];
            let r = command(&mut s, d.command, p, Some((d.x as f64 / 1e7, d.y as f64 / 1e7)));
            send(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command: d.command, result: r, ..Default::default() }));
        }
        _ => {}
    }
}

fn mission_ack(to: MavHeader, mt: MavMissionType) -> MavMessage {
    MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: to.system_id,
        target_component: to.component_id,
        mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
        mission_type: mt,
        ..Default::default()
    })
}

fn store(s: &mut Sim, mt: MavMissionType) -> &mut Vec<MISSION_ITEM_INT_DATA> {
    match mt {
        MavMissionType::MAV_MISSION_TYPE_FENCE => &mut s.fence,
        MavMissionType::MAV_MISSION_TYPE_RALLY => &mut s.rally,
        _ => &mut s.mission,
    }
}

fn mission_request(to: MavHeader, seq: u16, mt: MavMissionType) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA { seq, target_system: to.system_id, target_component: to.component_id, mission_type: mt })
}

fn set_mode(s: &mut Sim, m: u32) {
    if m == GUIDED || m == LOITER {
        s.target = Some((s.lat, s.lon, s.alt));
    }
    if m == AUTO {
        s.wp = s.wp.max(1); // item 0 is home
    }
    s.mode = m;
}

fn command(s: &mut Sim, cmd: MavCmd, p: [f32; 7], pos: Option<(f64, f64)>) -> MavResult {
    use MavResult::*;
    match cmd {
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => {
            if p[0] > 0.5 {
                s.armed = true;
                s.pending_text.push("Arming motors".into());
            } else if s.alt < 0.3 || p[1] == 21196.0 {
                s.armed = false;
            } else {
                return MAV_RESULT_DENIED;
            }
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_DO_SET_MODE => {
            set_mode(s, p[1] as u32);
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_NAV_TAKEOFF => {
            if !s.armed || s.mode != GUIDED {
                return MAV_RESULT_FAILED;
            }
            s.target = Some((s.lat, s.lon, p[6]));
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => {
            s.mode = RTL;
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_NAV_LAND => {
            s.mode = LAND;
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_DO_REPOSITION => {
            let Some((la, lo)) = pos else { return MAV_RESULT_DENIED };
            if !s.armed {
                return MAV_RESULT_DENIED;
            }
            s.mode = GUIDED;
            s.target = Some((la, lo, if p[6].is_finite() { p[6] } else { s.alt }));
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE => {
            if p[0] < 0.5 {
                s.mode = LOITER;
                s.target = Some((s.lat, s.lon, s.alt));
            } else {
                s.mode = AUTO;
            }
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_MISSION_START => {
            s.mode = AUTO;
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_DO_MOTOR_TEST => {
            if s.armed {
                return MAV_RESULT_DENIED;
            }
            s.pending_text.push(format!("Motor test: motor {} at {}% for {}s (x{})", p[0], p[2], p[3], p[4]));
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_DO_MOUNT_CONTROL | MavCmd::MAV_CMD_IMAGE_START_CAPTURE | MavCmd::MAV_CMD_IMAGE_STOP_CAPTURE | MavCmd::MAV_CMD_VIDEO_START_CAPTURE | MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE => {
            s.pending_text.push(format!("{cmd:?} {:?}", &p[..4]));
            MAV_RESULT_ACCEPTED
        }
        MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL => {
            if p[0] as u32 == 194 {
                s.pid_hz = if p[1] > 0.0 { 1e6 / p[1] } else { 0.0 };
            }
            MAV_RESULT_ACCEPTED
        }
        // Stream rates, identity requests, etc.: accept and ignore.
        _ => MAV_RESULT_ACCEPTED,
    }
}
