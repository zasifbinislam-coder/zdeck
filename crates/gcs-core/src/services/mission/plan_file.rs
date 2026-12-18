//! `.waypoints` files (QGC WPL 110 text format, used by Mission Planner / MAVProxy):
//! `seq current frame command p1 p2 p3 p4 lat lon alt autocontinue`, tab-separated.
//! Line with seq 0 is home.
//!
//! Also QGroundControl `.plan` files (JSON): simple mission items, home and nothing else. Geofence
//! and rally data in a `.plan` are ignored on import and written empty; survey / structure-scan
//! "complex items" are refused with a message, never silently dropped.
use super::item::{cmd, frame, GeoPoint, MissionItem, Plan};
use super::MissionError;
use std::fmt::Write as _;

pub fn to_wpl(plan: &Plan) -> String {
    let mut s = String::from("QGC WPL 110\n");
    let h = plan.home.unwrap_or_default();
    let _ = writeln!(s, "0\t1\t{}\t{}\t0\t0\t0\t0\t{:.8}\t{:.8}\t{:.6}\t1", frame::GLOBAL, cmd::WAYPOINT, h.lat, h.lon, h.alt);
    for (i, it) in plan.items.iter().enumerate() {
        let p = it.params;
        let _ = writeln!(
            s,
            "{}\t0\t{}\t{}\t{}\t{}\t{}\t{}\t{:.8}\t{:.8}\t{:.6}\t{}",
            i + 1,
            it.frame,
            it.command,
            p[0],
            p[1],
            p[2],
            p[3],
            it.lat,
            it.lon,
            it.alt,
            it.autocontinue as u8
        );
    }
    s
}

pub fn from_wpl(text: &str) -> Result<Plan, MissionError> {
    let mut lines = text.lines().enumerate().filter(|(_, l)| !l.trim().is_empty());
    match lines.next() {
        Some((_, h)) if h.trim().starts_with("QGC WPL 110") => {}
        _ => return Err(MissionError::File { line: 1, msg: "missing 'QGC WPL 110' header".into() }),
    }
    let mut plan = Plan::default();
    for (i, line) in lines {
        let err = |msg: &str| MissionError::File { line: i + 1, msg: msg.into() };
        let f: Vec<&str> = line.split_whitespace().collect();
        if f.len() < 12 {
            return Err(err("expected 12 fields"));
        }
        let num = |k: usize| f[k].parse::<f64>().map_err(|_| err(&format!("field {} is not a number", k + 1)));
        let seq = num(0)? as u32;
        let it = MissionItem {
            frame: MissionItem::normalize_frame(num(2)? as u8),
            command: num(3)? as u16,
            params: [num(4)? as f32, num(5)? as f32, num(6)? as f32, num(7)? as f32],
            lat: num(8)?,
            lon: num(9)?,
            alt: num(10)? as f32,
            autocontinue: num(11)? != 0.0,
        };
        if seq == 0 {
            plan.home = Some(GeoPoint { lat: it.lat, lon: it.lon, alt: it.alt }).filter(|h| h.lat != 0.0 || h.lon != 0.0);
        } else {
            plan.items.push(it);
        }
    }
    Ok(plan)
}

/// QGroundControl `.plan` JSON. `vehicle` picks the firmware/vehicle fields QGC wants.
pub fn to_qgc_plan(plan: &Plan, px4: bool) -> String {
    use serde_json::{json, Value};
    let num = |v: f64| if v.is_finite() { json!(v) } else { Value::Null };
    let items: Vec<Value> = plan
        .items
        .iter()
        .enumerate()
        .map(|(i, it)| {
            json!({
                "AMSLAltAboveTerrain": null,
                "Altitude": it.alt,
                "AltitudeMode": match it.frame { frame::GLOBAL => 2, frame::TERRAIN => 3, _ => 1 },
                "autoContinue": it.autocontinue,
                "command": it.command,
                "doJumpId": i + 1,
                "frame": it.frame,
                "params": [num(it.params[0] as f64), num(it.params[1] as f64), num(it.params[2] as f64), num(it.params[3] as f64), it.lat, it.lon, it.alt],
                "type": "SimpleItem",
            })
        })
        .collect();
    let h = plan.home.unwrap_or_default();
    let v = json!({
        "fileType": "Plan",
        "geoFence": { "circles": [], "polygons": [], "version": 2 },
        "groundStation": "GCS",
        "mission": {
            "cruiseSpeed": 15,
            "firmwareType": if px4 { 12 } else { 3 },
            "hoverSpeed": 5,
            "items": items,
            "plannedHomePosition": [h.lat, h.lon, h.alt],
            "vehicleType": 2,
            "version": 2,
        },
        "rallyPoints": { "points": [], "version": 2 },
        "version": 1,
    });
    serde_json::to_string_pretty(&v).unwrap_or_default()
}

pub fn from_qgc_plan(text: &str) -> Result<Plan, MissionError> {
    use serde_json::Value;
    let err = |msg: &str| MissionError::File { line: 0, msg: msg.into() };
    let v: Value = serde_json::from_str(text).map_err(|e| MissionError::File { line: e.line(), msg: format!("not valid JSON: {e}") })?;
    if v.get("fileType").and_then(Value::as_str) != Some("Plan") {
        return Err(err("not a QGroundControl plan (fileType is not \"Plan\")"));
    }
    let m = v.get("mission").ok_or_else(|| err("no mission section"))?;
    let mut plan = Plan::default();
    if let Some(h) = m.get("plannedHomePosition").and_then(Value::as_array) {
        let n = |k: usize| h.get(k).and_then(Value::as_f64).unwrap_or(0.0);
        plan.home = Some(GeoPoint { lat: n(0), lon: n(1), alt: n(2) as f32 }).filter(|g| g.lat != 0.0 || g.lon != 0.0);
    }
    for (i, it) in m.get("items").and_then(Value::as_array).map(|a| a.as_slice()).unwrap_or(&[]).iter().enumerate() {
        let kind = it.get("type").and_then(Value::as_str).unwrap_or("SimpleItem");
        if kind != "SimpleItem" {
            return Err(err(&format!(
                "item {} is a {} (survey / structure scan). Not supported yet: in QGroundControl convert it to plain waypoints first, or recreate it with the Survey tool here",
                i + 1,
                it.get("complexItemType").and_then(Value::as_str).unwrap_or(kind)
            )));
        }
        let p = it.get("params").and_then(Value::as_array).ok_or_else(|| err(&format!("item {} has no params", i + 1)))?;
        if p.len() < 7 {
            return Err(err(&format!("item {} needs 7 params", i + 1)));
        }
        let n = |k: usize| p[k].as_f64().filter(|x| x.is_finite()).unwrap_or(0.0); // null = NaN = "unchanged"
        let command = it.get("command").and_then(Value::as_u64).ok_or_else(|| err(&format!("item {} has no command", i + 1)))?;
        let frame = it.get("frame").and_then(Value::as_u64).unwrap_or(frame::RELATIVE as u64);
        plan.items.push(MissionItem {
            command: command as u16,
            frame: MissionItem::normalize_frame(frame as u8),
            params: [n(0) as f32, n(1) as f32, n(2) as f32, n(3) as f32],
            lat: n(4),
            lon: n(5),
            alt: n(6) as f32,
            autocontinue: it.get("autoContinue").and_then(Value::as_bool).unwrap_or(true),
        });
    }
    Ok(plan)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let plan = Plan {
            home: Some(GeoPoint { lat: 23.8103, lon: 90.4125, alt: 12.0 }),
            items: vec![
                MissionItem::waypoint(23.81, 90.41, 30.0, frame::RELATIVE),
                MissionItem { command: cmd::TAKEOFF, ..MissionItem::waypoint(0.0, 0.0, 20.0, frame::RELATIVE) },
                MissionItem::new(cmd::RTL),
            ],
        };
        let back = from_wpl(&to_wpl(&plan)).unwrap();
        assert_eq!(back.items.len(), 3);
        assert_eq!(back.items[2].command, cmd::RTL);
        assert!((back.items[0].lat - 23.81).abs() < 1e-8);
        assert_eq!(back.home.unwrap().alt, 12.0);
    }

    #[test]
    fn mission_planner_sample() {
        let t = "QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35.363262\t149.165237\t584.090000\t1\n1\t0\t3\t22\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t0.00000000\t20.000000\t1\n";
        let p = from_wpl(t).unwrap();
        assert_eq!(p.items[0].command, cmd::TAKEOFF);
        assert!(from_wpl("garbage").is_err());
    }

    #[test]
    fn qgc_plan_roundtrip() {
        let plan = Plan {
            home: Some(GeoPoint { lat: 23.8103, lon: 90.4125, alt: 12.0 }),
            items: vec![
                MissionItem { command: cmd::TAKEOFF, ..MissionItem::waypoint(0.0, 0.0, 20.0, frame::RELATIVE) },
                MissionItem { params: [0.0, 2.0, 0.0, 90.0], ..MissionItem::waypoint(23.81, 90.41, 30.5, frame::RELATIVE) },
                MissionItem::new(cmd::RTL),
            ],
        };
        for px4 in [false, true] {
            let back = from_qgc_plan(&to_qgc_plan(&plan, px4)).unwrap();
            assert_eq!(back, plan);
        }
    }

    #[test]
    fn qgc_plan_from_qgroundcontrol() {
        let t = r#"{"fileType":"Plan","geoFence":{"circles":[],"polygons":[],"version":2},"groundStation":"QGroundControl",
          "mission":{"cruiseSpeed":15,"firmwareType":12,"hoverSpeed":5,"items":[
            {"AMSLAltAboveTerrain":null,"Altitude":25,"AltitudeMode":1,"autoContinue":true,"command":22,"doJumpId":1,"frame":3,"params":[15,0,0,null,47.39,8.54,25],"type":"SimpleItem"},
            {"autoContinue":true,"command":16,"doJumpId":2,"frame":3,"params":[0,0,0,null,47.391,8.541,25],"type":"SimpleItem"}],
          "plannedHomePosition":[47.39,8.54,488.0],"vehicleType":2,"version":2},"rallyPoints":{"points":[],"version":2},"version":1}"#;
        let p = from_qgc_plan(t).unwrap();
        assert_eq!(p.items.len(), 2);
        assert_eq!(p.items[0].command, cmd::TAKEOFF);
        assert_eq!(p.items[0].params, [15.0, 0.0, 0.0, 0.0]);
        assert_eq!(p.home.unwrap().alt, 488.0);
    }

    #[test]
    fn qgc_plan_refuses_what_it_cannot_load() {
        let complex = r#"{"fileType":"Plan","mission":{"items":[{"type":"ComplexItem","complexItemType":"survey"}]}}"#;
        let e = from_qgc_plan(complex).unwrap_err().to_string();
        assert!(e.contains("survey"), "{e}");
        assert!(from_qgc_plan("{}").is_err());
        assert!(from_qgc_plan("nope").is_err());
    }
}
