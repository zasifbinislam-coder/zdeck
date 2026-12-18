//! Spectator mode: a tiny read-only web server so phones/tablets on the same network can watch
//! the flight in a browser (no app install). Std only, one thread per client.
//!
//! * Off by default. Every start makes a new random token; every request must carry `?k=<token>`
//!   (wrong/missing → 403). Nothing can be sent to the vehicle through it.
//! * `GET /` → the self-contained page (`spectator.html`, no CDN; works offline).
//! * `GET /events` → Server-Sent Events: the latest frame (JSON from the desktop app) whenever
//!   it changes, a comment ping every 15 s. Max 8 viewers (→ 503).
//! * `GET /tiles/{osm|satellite}/{z}/{x}/{y}` → map tiles from the shared disk cache.
use super::tiles::{content_type, parse_tile_path, TileCache};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub const MAX_CLIENTS: usize = 8;
const PAGE: &str = include_str!("spectator.html");

struct Shared {
    frame: Mutex<(u64, String)>,
    cv: Condvar,
    stop: AtomicBool,
    clients: AtomicUsize,
    token: String,
    tiles: Option<Arc<TileCache>>,
}

pub struct SpectatorServer {
    addr: SocketAddr,
    shared: Arc<Shared>,
}

/// 128-bit random token from the OS (via std's RandomState keys) + time; URL-safe hex.
pub fn new_token() -> String {
    use std::collections::hash_map::RandomState;
    use std::hash::{BuildHasher, Hasher};
    let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0);
    let mut out = String::new();
    for i in 0..2u64 {
        let mut h = RandomState::new().build_hasher();
        h.write_u128(t);
        h.write_u64(i);
        out.push_str(&format!("{:016x}", h.finish()));
    }
    out
}

fn eq_ct(a: &str, b: &str) -> bool {
    a.len() == b.len() && a.bytes().zip(b.bytes()).fold(0u8, |acc, (x, y)| acc | (x ^ y)) == 0
}

impl SpectatorServer {
    /// `bind` e.g. "0.0.0.0:8765" (LAN) or "127.0.0.1:0" (tests).
    pub fn start(bind: &str, token: String, tiles: Option<Arc<TileCache>>) -> io::Result<Self> {
        let listener = TcpListener::bind(bind)?;
        listener.set_nonblocking(true)?;
        let addr = listener.local_addr()?;
        let shared = Arc::new(Shared {
            frame: Mutex::new((0, "{}".into())),
            cv: Condvar::new(),
            stop: AtomicBool::new(false),
            clients: AtomicUsize::new(0),
            token,
            tiles,
        });
        let s2 = shared.clone();
        thread::Builder::new().name("gcs-spectator".into()).spawn(move || {
            while !s2.stop.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        let s3 = s2.clone();
                        let _ = thread::Builder::new().name("gcs-spectator-client".into()).spawn(move || {
                            if let Err(e) = handle(stream, &s3) {
                                log::debug!("spectator client: {e}");
                            }
                        });
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => thread::sleep(Duration::from_millis(50)),
                    Err(e) => {
                        log::warn!("spectator accept: {e}");
                        thread::sleep(Duration::from_millis(200));
                    }
                }
            }
        })?;
        Ok(Self { addr, shared })
    }

    pub fn port(&self) -> u16 {
        self.addr.port()
    }
    pub fn token(&self) -> &str {
        &self.shared.token
    }
    pub fn clients(&self) -> usize {
        self.shared.clients.load(Ordering::Relaxed)
    }

    /// Latest state for viewers (JSON). Cheap; viewers are woken only when it changes.
    pub fn publish(&self, json: String) {
        let mut g = self.shared.frame.lock().unwrap_or_else(|e| e.into_inner());
        if g.1 != json {
            g.0 += 1;
            g.1 = json;
            self.shared.cv.notify_all();
        }
    }

    pub fn stop(&self) {
        self.shared.stop.store(true, Ordering::Release);
        self.shared.cv.notify_all();
    }
}

impl Drop for SpectatorServer {
    fn drop(&mut self) {
        self.stop();
    }
}

fn respond(s: &mut TcpStream, status: &str, ct: &str, body: &[u8], extra: &str) -> io::Result<()> {
    write!(s, "HTTP/1.1 {status}\r\nContent-Type: {ct}\r\nContent-Length: {}\r\nConnection: close\r\nX-Content-Type-Options: nosniff\r\n{extra}\r\n", body.len())?;
    s.write_all(body)?;
    s.flush()
}

fn handle(mut stream: TcpStream, sh: &Shared) -> io::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(3)))?;
    stream.set_write_timeout(Some(Duration::from_secs(3)))?;
    let mut reader = BufReader::new(stream.try_clone()?.take(8192));
    let mut line = String::new();
    reader.read_line(&mut line)?;
    // drain headers
    let mut h = String::new();
    while reader.read_line(&mut h)? > 2 {
        h.clear();
    }
    let mut parts = line.split_whitespace();
    let (method, target) = (parts.next().unwrap_or(""), parts.next().unwrap_or("/"));
    if method != "GET" {
        return respond(&mut stream, "405 Method Not Allowed", "text/plain", b"read-only", "");
    }
    let (path, query) = target.split_once('?').unwrap_or((target, ""));
    let key = query.split('&').find_map(|kv| kv.strip_prefix("k=")).unwrap_or("");
    if !eq_ct(key, &sh.token) {
        return respond(&mut stream, "403 Forbidden", "text/plain", b"This live view link has expired. Ask for a new one.", "");
    }
    match path {
        "/" => respond(&mut stream, "200 OK", "text/html; charset=utf-8", PAGE.as_bytes(), "Cache-Control: no-store\r\n"),
        "/events" => events(stream, sh),
        p if p.starts_with("/tiles/") => {
            let Some((layer, z, x, y)) = parse_tile_path(&p["/tiles".len()..]) else {
                return respond(&mut stream, "400 Bad Request", "text/plain", b"bad tile", "");
            };
            match sh.tiles.as_ref().map(|c| c.get(layer, z, x, y, None)) {
                Some(Ok(b)) => respond(&mut stream, "200 OK", content_type(&b), &b, "Cache-Control: max-age=86400\r\n"),
                _ => respond(&mut stream, "404 Not Found", "text/plain", b"tile unavailable", ""),
            }
        }
        _ => respond(&mut stream, "404 Not Found", "text/plain", b"not found", ""),
    }
}

fn events(mut stream: TcpStream, sh: &Shared) -> io::Result<()> {
    if sh.clients.fetch_add(1, Ordering::AcqRel) >= MAX_CLIENTS {
        sh.clients.fetch_sub(1, Ordering::AcqRel);
        return respond(&mut stream, "503 Service Unavailable", "text/plain", b"too many viewers", "Retry-After: 10\r\n");
    }
    struct Guard<'a>(&'a AtomicUsize);
    impl Drop for Guard<'_> {
        fn drop(&mut self) {
            self.0.fetch_sub(1, Ordering::AcqRel);
        }
    }
    let _g = Guard(&sh.clients);
    write!(stream, "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\nConnection: keep-alive\r\nX-Accel-Buffering: no\r\n\r\nretry: 2000\n\n")?;
    let mut seen = u64::MAX;
    let mut last_write = Instant::now();
    loop {
        if sh.stop.load(Ordering::Acquire) {
            return Ok(());
        }
        let msg = {
            let g = sh.frame.lock().unwrap_or_else(|e| e.into_inner());
            let (g, _) = sh.cv.wait_timeout_while(g, Duration::from_secs(1), |f| f.0 == seen && !sh.stop.load(Ordering::Acquire)).unwrap_or_else(|e| e.into_inner());
            if g.0 != seen {
                seen = g.0;
                Some(g.1.clone())
            } else {
                None
            }
        };
        match msg {
            Some(m) => {
                // JSON has no raw newlines from serde_json::to_string; strip defensively.
                write!(stream, "data: {}\n\n", m.replace('\n', " "))?;
                stream.flush()?;
                last_write = Instant::now();
            }
            None if last_write.elapsed() > Duration::from_secs(15) => {
                stream.write_all(b": ping\n\n")?;
                stream.flush()?;
                last_write = Instant::now();
            }
            None => {}
        }
    }
}

/// This machine's LAN address as other devices see it (no packet is sent).
pub fn lan_ip() -> Option<std::net::IpAddr> {
    for probe in ["8.8.8.8:80", "192.168.1.1:80", "10.0.0.1:80"] {
        if let Ok(s) = std::net::UdpSocket::bind("0.0.0.0:0") {
            if s.connect(probe).is_ok() {
                if let Ok(a) = s.local_addr() {
                    if !a.ip().is_loopback() && !a.ip().is_unspecified() {
                        return Some(a.ip());
                    }
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn get(port: u16, path: &str) -> (String, String) {
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        write!(s, "GET {path} HTTP/1.1\r\nHost: x\r\n\r\n").unwrap();
        let mut out = String::new();
        let _ = s.read_to_string(&mut out);
        let (head, body) = out.split_once("\r\n\r\n").unwrap_or((&out, ""));
        (head.to_string(), body.to_string())
    }

    #[test]
    fn token_required_and_page_served() {
        let srv = SpectatorServer::start("127.0.0.1:0", "secret123".into(), None).unwrap();
        assert!(get(srv.port(), "/").0.starts_with("HTTP/1.1 403"));
        assert!(get(srv.port(), "/?k=wrong").0.starts_with("HTTP/1.1 403"));
        let (h, b) = get(srv.port(), "/?k=secret123");
        assert!(h.starts_with("HTTP/1.1 200"), "{h}");
        assert!(b.contains("<!doctype html>"));
        assert!(get(srv.port(), "/nope?k=secret123").0.starts_with("HTTP/1.1 404"));
    }

    #[test]
    fn events_stream_published_frames() {
        let srv = SpectatorServer::start("127.0.0.1:0", "t".into(), None).unwrap();
        srv.publish(r#"{"alt":1}"#.into());
        let mut s = TcpStream::connect(("127.0.0.1", srv.port())).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        write!(s, "GET /events?k=t HTTP/1.1\r\n\r\n").unwrap();
        let mut r = BufReader::new(s);
        let mut got = Vec::new();
        let end = Instant::now() + Duration::from_secs(3);
        let mut published = false;
        while Instant::now() < end && got.len() < 2 {
            let mut l = String::new();
            if r.read_line(&mut l).is_err() {
                break;
            }
            if let Some(d) = l.strip_prefix("data: ") {
                got.push(d.trim().to_string());
                if !published {
                    published = true;
                    srv.publish(r#"{"alt":2}"#.into());
                }
            }
        }
        assert_eq!(got, vec![r#"{"alt":1}"#, r#"{"alt":2}"#]);
        assert_eq!(srv.clients(), 1);
    }

    #[test]
    fn viewer_limit() {
        let srv = SpectatorServer::start("127.0.0.1:0", "t".into(), None).unwrap();
        let mut keep = Vec::new();
        for _ in 0..MAX_CLIENTS {
            let mut s = TcpStream::connect(("127.0.0.1", srv.port())).unwrap();
            write!(s, "GET /events?k=t HTTP/1.1\r\n\r\n").unwrap();
            keep.push(s);
        }
        let end = Instant::now() + Duration::from_secs(2);
        while srv.clients() < MAX_CLIENTS && Instant::now() < end {
            thread::sleep(Duration::from_millis(10));
        }
        assert!(get(srv.port(), "/events?k=t").0.starts_with("HTTP/1.1 503"));
        drop(keep);
    }

    #[test]
    fn tokens_are_random() {
        let (a, b) = (new_token(), new_token());
        assert_eq!(a.len(), 32);
        assert_ne!(a, b);
    }
}
