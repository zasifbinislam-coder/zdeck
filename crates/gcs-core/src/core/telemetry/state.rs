//! Thread-safe VehicleState. The link worker writes; the UI side polls `snapshot_if_changed`
//! from its own ~60 Hz timer, so the UI never blocks on, or is flooded by, the MAVLink thread.
//! (Attitude/GPS/Battery/VFR arrive in Phase 2.)
use crate::core::mavlink::autopilot::VehicleInfo;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

pub const VEHICLE_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Debug, Clone, Default)]
pub struct VehicleState {
    pub link_up: bool,
    pub vehicle: Option<VehicleInfo>,
    pub last_heartbeat: Option<Instant>,
    /// Other vehicles heard on the same link (we control `vehicle`; these are ignored until chosen).
    pub others: Vec<VehicleInfo>,
    /// The same vehicles with their last reported position and battery (fleet view).
    pub others_live: Vec<crate::core::mavlink::lock::OtherLive>,
    pub packets_rx: u64,
    /// What the link actually opened (e.g. the baud auto-detection found). None until connected.
    pub resolved: Option<crate::core::transport::TransportConfig>,
    /// Last connect error, for the UI ("no MAVLink on COM5 at any baud rate").
    pub last_error: Option<String>,
    /// The vehicle's last valid frame used the JIYI P2 start byte (0xEB). Only a P2 does that.
    pub p2_link: bool,
}

impl VehicleState {
    pub fn vehicle_alive(&self) -> bool {
        self.last_heartbeat.map_or(false, |t| t.elapsed() < VEHICLE_TIMEOUT)
    }
}

#[derive(Default)]
pub struct SharedState {
    inner: Mutex<VehicleState>,
    version: AtomicU64,
}

impl SharedState {
    /// Mutate state; bumps version only if the closure returns true (i.e. something UI-visible changed).
    pub fn update(&self, f: impl FnOnce(&mut VehicleState) -> bool) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if f(&mut g) {
            self.version.fetch_add(1, Ordering::Release);
        }
    }

    /// Returns a snapshot only when state changed since `last_seen`; UI emits only on Some.
    pub fn snapshot_if_changed(&self, last_seen: &mut u64) -> Option<VehicleState> {
        let v = self.version.load(Ordering::Acquire);
        if v == *last_seen {
            return None;
        }
        *last_seen = v;
        Some(self.inner.lock().unwrap_or_else(|e| e.into_inner()).clone())
    }

    pub fn snapshot(&self) -> VehicleState {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    /// Cheap read of "is this a JIYI P2 link" (no full-state clone).
    pub fn p2_link(&self) -> bool {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).p2_link
    }
}
