//! Geofence and rally points over the MAVLink mission microservice (`mission_type` 1 and 2).
//!
//! Same handshake as missions (COUNT → REQUEST_INT/ITEM_INT → ACK) but without ArduPilot's home
//! item at index 0, and on its own channel so it never mixes with a running mission transfer.
//! Calls block (≤ ~10 s with retries) and are meant for Tauri's worker pool.
use super::mission::MissionItem;
use crate::core::mavlink::{MavHeader, MavMessage, MavSender, MessageRouter, Subscription, TargetFn};
use mavlink::ardupilotmega::{
    MavMissionResult, MavMissionType, MISSION_ACK_DATA, MISSION_CLEAR_ALL_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA,
    MISSION_REQUEST_INT_DATA, MISSION_REQUEST_LIST_DATA,
};
use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const TIMEOUT: Duration = Duration::from_millis(1500);
const RETRIES: u32 = 5;

/// MAV_CMD values used by fence / rally items.
pub mod cmd {
    pub const FENCE_RETURN_POINT: u16 = 5000;
    pub const FENCE_POLYGON_INCLUSION: u16 = 5001;
    pub const FENCE_POLYGON_EXCLUSION: u16 = 5002;
    pub const FENCE_CIRCLE_INCLUSION: u16 = 5003;
    pub const FENCE_CIRCLE_EXCLUSION: u16 = 5004;
    pub const RALLY_POINT: u16 = 5100;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum GeoKind {
    Fence,
    Rally,
}

impl GeoKind {
    fn mtype(self) -> MavMissionType {
        match self {
            Self::Fence => MavMissionType::MAV_MISSION_TYPE_FENCE,
            Self::Rally => MavMissionType::MAV_MISSION_TYPE_RALLY,
        }
    }
}

enum Msg {
    Request(u16),
    Count(u16),
    Item(Box<MISSION_ITEM_INT_DATA>),
    Ack(MavMissionResult),
}

type Slot = Arc<Mutex<Option<(MavMissionType, Sender<Msg>)>>>;

pub struct GeoService {
    sender: Arc<dyn MavSender>,
    target: TargetFn,
    slot: Slot,
    busy: AtomicBool,
    _sub: Subscription,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl GeoService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> Self {
        let slot: Slot = Arc::default();
        let s2 = slot.clone();
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, msg: &MavMessage| {
            let g = lock(&s2);
            let Some((want, tx)) = g.as_ref() else { return };
            let _ = match msg {
                MavMessage::MISSION_REQUEST_INT(d) if d.mission_type == *want => tx.send(Msg::Request(d.seq)),
                MavMessage::MISSION_REQUEST(d) if d.mission_type == *want => tx.send(Msg::Request(d.seq)),
                MavMessage::MISSION_COUNT(d) if d.mission_type == *want => tx.send(Msg::Count(d.count)),
                MavMessage::MISSION_ITEM_INT(d) if d.mission_type == *want => tx.send(Msg::Item(Box::new(d.clone()))),
                MavMessage::MISSION_ACK(d) if d.mission_type == *want => tx.send(Msg::Ack(d.mavtype)),
                _ => Ok(()),
            };
        }));
        Self { sender, target, slot, busy: AtomicBool::new(false), _sub: sub }
    }

    fn session<T>(&self, kind: GeoKind, f: impl FnOnce(&Self, u8, u8, &Receiver<Msg>) -> Result<T, String>) -> Result<T, String> {
        let t = (self.target)().ok_or("no vehicle")?;
        if self.busy.swap(true, Ordering::AcqRel) {
            return Err("another fence/rally transfer is running".into());
        }
        let (tx, rx) = mpsc::channel();
        *lock(&self.slot) = Some((kind.mtype(), tx));
        let r = f(self, t.system_id, t.component_id, &rx);
        *lock(&self.slot) = None;
        self.busy.store(false, Ordering::Release);
        r
    }

    /// Sends `msg`, then waits for a reply `pick` accepts; resends `msg` on silence.
    fn exchange<T>(&self, rx: &Receiver<Msg>, msg: &MavMessage, mut pick: impl FnMut(Msg) -> Option<Result<T, String>>) -> Result<T, String> {
        for _ in 0..=RETRIES {
            self.sender.send(msg)?;
            loop {
                match rx.recv_timeout(TIMEOUT) {
                    Ok(m) => {
                        if let Some(r) = pick(m) {
                            return r;
                        }
                    }
                    Err(RecvTimeoutError::Timeout) => break,
                    Err(RecvTimeoutError::Disconnected) => return Err("link closed".into()),
                }
            }
        }
        Err("the vehicle did not answer (timeout)".into())
    }

    pub fn download(&self, kind: GeoKind) -> Result<Vec<MissionItem>, String> {
        self.session(kind, |me, sys, comp, rx| {
            let mt = kind.mtype();
            let count = me.exchange(
                rx,
                &MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA { target_system: sys, target_component: comp, mission_type: mt }),
                |m| match m {
                    Msg::Count(n) => Some(Ok(n)),
                    _ => None,
                },
            )?;
            let mut items = Vec::with_capacity(count as usize);
            for seq in 0..count {
                let it = me.exchange(
                    rx,
                    &MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA { seq, target_system: sys, target_component: comp, mission_type: mt }),
                    |m| match m {
                        Msg::Item(d) if d.seq == seq => Some(Ok(MissionItem::from_wire(&d))),
                        _ => None,
                    },
                )?;
                items.push(it);
            }
            me.sender.send(&MavMessage::MISSION_ACK(MISSION_ACK_DATA { target_system: sys, target_component: comp, mavtype: MavMissionResult::MAV_MISSION_ACCEPTED, mission_type: mt, ..Default::default() }))?;
            Ok(items)
        })
    }

    pub fn upload(&self, kind: GeoKind, items: &[MissionItem]) -> Result<(), String> {
        if items.is_empty() {
            return self.clear(kind);
        }
        self.session(kind, |me, sys, comp, rx| {
            let mt = kind.mtype();
            let mut wire = Vec::with_capacity(items.len());
            for (i, it) in items.iter().enumerate() {
                let mut w = it.to_wire(i as u16, sys, comp).map_err(|e| format!("item {}: {e}", i + 1))?;
                w.mission_type = mt;
                wire.push(w);
            }
            let mut msg = MavMessage::MISSION_COUNT(MISSION_COUNT_DATA { count: wire.len() as u16, target_system: sys, target_component: comp, mission_type: mt, ..Default::default() });
            for _ in 0..(wire.len() as u32 * (RETRIES + 1) + RETRIES + 2) {
                let reply = me.exchange(rx, &msg, |m| match m {
                    Msg::Request(seq) => Some(Ok(Some(seq))),
                    Msg::Ack(r) if r == MavMissionResult::MAV_MISSION_ACCEPTED => Some(Ok(None)),
                    Msg::Ack(r) => Some(Err(format!("vehicle rejected it: {r:?}"))),
                    _ => None,
                })?;
                match reply {
                    None => return Ok(()),
                    Some(seq) => {
                        let w = wire.get(seq as usize).ok_or("the vehicle asked for an item that doesn't exist")?;
                        msg = MavMessage::MISSION_ITEM_INT(w.clone());
                    }
                }
            }
            Err("upload did not complete".into())
        })
    }

    pub fn clear(&self, kind: GeoKind) -> Result<(), String> {
        self.session(kind, |me, sys, comp, rx| {
            me.exchange(
                rx,
                &MavMessage::MISSION_CLEAR_ALL(MISSION_CLEAR_ALL_DATA { target_system: sys, target_component: comp, mission_type: kind.mtype() }),
                |m| match m {
                    Msg::Ack(r) if r == MavMissionResult::MAV_MISSION_ACCEPTED => Some(Ok(())),
                    Msg::Ack(r) => Some(Err(format!("vehicle rejected it: {r:?}"))),
                    _ => None,
                },
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::{Autopilot, Target, VehicleClass};
    use std::collections::HashMap;
    use std::sync::OnceLock;

    /// Stores items per mission type, like a vehicle does.
    struct Fake {
        sink: OnceLock<crate::core::mavlink::MessageSink>,
        store: Mutex<HashMap<u8, Vec<MISSION_ITEM_INT_DATA>>>,
        incoming: Mutex<(u8, u16, Vec<MISSION_ITEM_INT_DATA>)>,
    }
    impl Fake {
        fn reply(&self, m: MavMessage) {
            (self.sink.get().unwrap())(&MavHeader::default(), &m);
        }
    }
    impl MavSender for Fake {
        fn send(&self, msg: &MavMessage) -> Result<(), String> {
            match msg {
                MavMessage::MISSION_COUNT(d) => {
                    *self.incoming.lock().unwrap() = (d.mission_type as u8, d.count, vec![]);
                    self.reply(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA { seq: 0, target_system: 255, target_component: 0, mission_type: d.mission_type }));
                }
                MavMessage::MISSION_ITEM_INT(d) => {
                    let (t, n, done) = {
                        let mut g = self.incoming.lock().unwrap();
                        g.2.push(d.clone());
                        (g.0, g.1, g.2.len() as u16)
                    };
                    if done == n {
                        let items = std::mem::take(&mut self.incoming.lock().unwrap().2);
                        self.store.lock().unwrap().insert(t, items);
                        self.reply(MavMessage::MISSION_ACK(MISSION_ACK_DATA { mission_type: d.mission_type, mavtype: MavMissionResult::MAV_MISSION_ACCEPTED, target_system: 255, target_component: 0, ..Default::default() }));
                    } else {
                        self.reply(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA { seq: done, target_system: 255, target_component: 0, mission_type: d.mission_type }));
                    }
                }
                MavMessage::MISSION_REQUEST_LIST(d) => {
                    let n = self.store.lock().unwrap().get(&(d.mission_type as u8)).map_or(0, |v| v.len());
                    self.reply(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA { count: n as u16, target_system: 255, target_component: 0, mission_type: d.mission_type, ..Default::default() }));
                }
                MavMessage::MISSION_REQUEST_INT(d) => {
                    let it = self.store.lock().unwrap().get(&(d.mission_type as u8)).unwrap()[d.seq as usize].clone();
                    self.reply(MavMessage::MISSION_ITEM_INT(it));
                }
                MavMessage::MISSION_CLEAR_ALL(d) => {
                    self.store.lock().unwrap().remove(&(d.mission_type as u8));
                    self.reply(MavMessage::MISSION_ACK(MISSION_ACK_DATA { mission_type: d.mission_type, mavtype: MavMissionResult::MAV_MISSION_ACCEPTED, target_system: 255, target_component: 0, ..Default::default() }));
                }
                _ => {}
            }
            Ok(())
        }
    }

    fn setup() -> (GeoService, Arc<Fake>, MessageRouter) {
        let router = MessageRouter::new();
        let fake = Arc::new(Fake { sink: OnceLock::new(), store: Mutex::default(), incoming: Mutex::default() });
        let _ = fake.sink.set(router.sink());
        let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
        (GeoService::start(fake.clone(), &router, target), fake, router)
    }

    fn poly(lat: f64, lon: f64, n: f32) -> MissionItem {
        MissionItem { command: cmd::FENCE_POLYGON_INCLUSION, frame: 0, params: [n, 0.0, 0.0, 0.0], lat, lon, alt: 0.0, autocontinue: true }
    }

    #[test]
    fn fence_and_rally_round_trip_independently() {
        let (svc, fake, _r) = setup();
        let fence = vec![poly(23.80, 90.40, 3.0), poly(23.81, 90.41, 3.0), poly(23.80, 90.42, 3.0)];
        let rally = vec![MissionItem { command: cmd::RALLY_POINT, frame: 3, params: [0.0; 4], lat: 23.9, lon: 90.5, alt: 30.0, autocontinue: true }];
        svc.upload(GeoKind::Fence, &fence).unwrap();
        svc.upload(GeoKind::Rally, &rally).unwrap();
        // stored under the right mission types
        assert_eq!(fake.store.lock().unwrap().get(&1).unwrap().len(), 3);
        assert_eq!(fake.store.lock().unwrap().get(&2).unwrap().len(), 1);
        let got = svc.download(GeoKind::Fence).unwrap();
        assert_eq!(got.len(), 3);
        assert_eq!(got[1].lat, 23.81);
        assert_eq!(got[0].params[0], 3.0);
        assert_eq!(svc.download(GeoKind::Rally).unwrap()[0].alt, 30.0);
        svc.clear(GeoKind::Fence).unwrap();
        assert!(svc.download(GeoKind::Fence).unwrap().is_empty());
        assert_eq!(svc.download(GeoKind::Rally).unwrap().len(), 1);
    }

    #[test]
    fn no_vehicle_is_an_error() {
        let router = MessageRouter::new();
        let fake = Arc::new(Fake { sink: OnceLock::new(), store: Mutex::default(), incoming: Mutex::default() });
        let svc = GeoService::start(fake, &router, Arc::new(|| None));
        assert!(svc.download(GeoKind::Fence).is_err());
    }
}

/// Protocol-neutral fence/rally boundary used by the UI shell. `GeoService` is the MAVLink implementation.
pub trait GeoClient: Send + Sync {
    fn download(&self, kind: GeoKind) -> Result<Vec<MissionItem>, String>;
    fn upload(&self, kind: GeoKind, items: &[MissionItem]) -> Result<(), String>;
    fn clear(&self, kind: GeoKind) -> Result<(), String>;
}

impl GeoClient for GeoService {
    fn download(&self, kind: GeoKind) -> Result<Vec<MissionItem>, String> {
        GeoService::download(self, kind)
    }
    fn upload(&self, kind: GeoKind, items: &[MissionItem]) -> Result<(), String> {
        GeoService::upload(self, kind, items)
    }
    fn clear(&self, kind: GeoKind) -> Result<(), String> {
        GeoService::clear(self, kind)
    }
}
