//! Fan-out of inbound MAVLink messages to services (params, mission, telemetry...).
//!
//! The router's sink runs on the `gcs-link` thread, so subscribers must be cheap: filter by
//! message type and forward into their own channel. Never block or do I/O in a subscriber.
use super::link::MessageSink;
use mavlink::ardupilotmega::MavMessage;
use mavlink::MavHeader;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, RwLock, Weak};

type Subs = RwLock<Vec<(u64, MessageSink)>>;

#[derive(Default)]
pub struct MessageRouter {
    subs: Arc<Subs>,
    next_id: AtomicU64,
}

impl MessageRouter {
    pub fn new() -> Self {
        Self::default()
    }

    /// The sink to hand to `LinkManager::start`.
    pub fn sink(&self) -> MessageSink {
        let subs = self.subs.clone();
        Arc::new(move |hdr: &MavHeader, msg: &MavMessage| {
            let subs = subs.read().unwrap_or_else(|e| e.into_inner());
            for (_, f) in subs.iter() {
                f(hdr, msg);
            }
        })
    }

    /// Registers a subscriber. It stays registered until the returned `Subscription` is dropped.
    #[must_use = "the subscription is removed when this value is dropped"]
    pub fn subscribe(&self, f: MessageSink) -> Subscription {
        let id = self.next_id.fetch_add(1, Ordering::Relaxed);
        self.subs.write().unwrap_or_else(|e| e.into_inner()).push((id, f));
        Subscription { id, subs: Arc::downgrade(&self.subs) }
    }
}

pub struct Subscription {
    id: u64,
    subs: Weak<Subs>,
}

impl Drop for Subscription {
    fn drop(&mut self) {
        if let Some(subs) = self.subs.upgrade() {
            subs.write().unwrap_or_else(|e| e.into_inner()).retain(|(id, _)| *id != self.id);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::ardupilotmega::HEARTBEAT_DATA;
    use std::sync::atomic::AtomicUsize;

    #[test]
    fn subscribe_and_unsubscribe() {
        let r = MessageRouter::new();
        let n = Arc::new(AtomicUsize::new(0));
        let n2 = n.clone();
        let sub = r.subscribe(Arc::new(move |_: &MavHeader, _: &MavMessage| {
            n2.fetch_add(1, Ordering::Relaxed);
        }));
        let sink = r.sink();
        let msg = MavMessage::HEARTBEAT(HEARTBEAT_DATA::default());
        sink(&MavHeader::default(), &msg);
        drop(sub);
        sink(&MavHeader::default(), &msg);
        assert_eq!(n.load(Ordering::Relaxed), 1);
    }
}
