//! Mission item model (what the editor and files use) and conversion to/from the wire.
//!
//! The model is deliberately "literal": one item = one MAVLink mission item, so an
//! upload → download round trip is lossless, including commands the editor doesn't know.
use super::MissionError;
use mavlink::ardupilotmega::{MavCmd, MavFrame, MISSION_ITEM_DATA, MISSION_ITEM_INT_DATA};
use num_traits::FromPrimitive;
use serde::{Deserialize, Serialize};

pub mod cmd {
    pub const WAYPOINT: u16 = 16;
    pub const LOITER_UNLIM: u16 = 17;
    pub const LOITER_TURNS: u16 = 18;
    pub const LOITER_TIME: u16 = 19;
    pub const RTL: u16 = 20;
    pub const LAND: u16 = 21;
    pub const TAKEOFF: u16 = 22;
    pub const DO_CHANGE_SPEED: u16 = 178;
    /// PX4 prefers this ROI form.
    pub const DO_SET_ROI_LOCATION: u16 = 195;
    /// ArduPilot ROI.
    pub const DO_SET_ROI: u16 = 201;
    pub const DO_SET_CAM_TRIGG_DIST: u16 = 206;
}

/// MAV_FRAME values used for mission items (the `_INT` variants are normalised away).
pub mod frame {
    /// Altitude above mean sea level.
    pub const GLOBAL: u8 = 0;
    /// No position (DO_ commands).
    pub const MISSION: u8 = 2;
    /// Altitude relative to home.
    pub const RELATIVE: u8 = 3;
    /// Altitude above terrain.
    pub const TERRAIN: u8 = 10;
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct GeoPoint {
    pub lat: f64,
    pub lon: f64,
    /// Metres AMSL.
    pub alt: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MissionItem {
    pub command: u16,
    pub frame: u8,
    pub params: [f32; 4],
    /// Degrees (stored on the wire as 1e7 integers).
    pub lat: f64,
    pub lon: f64,
    pub alt: f32,
    pub autocontinue: bool,
}

/// A mission as the editor sees it. ArduPilot's "home" item (seq 0) is kept separate.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Plan {
    pub home: Option<GeoPoint>,
    pub items: Vec<MissionItem>,
}

impl MissionItem {
    pub fn new(command: u16) -> Self {
        Self { command, frame: frame::MISSION, params: [0.0; 4], lat: 0.0, lon: 0.0, alt: 0.0, autocontinue: true }
    }

    pub fn waypoint(lat: f64, lon: f64, alt: f32, frame: u8) -> Self {
        Self { command: cmd::WAYPOINT, frame, params: [0.0; 4], lat, lon, alt, autocontinue: true }
    }

    pub fn has_position(&self) -> bool {
        matches!(self.command, 16 | 17 | 18 | 19 | 21 | 22 | 31 | 82 | 84 | 85 | 195 | 201)
    }

    pub fn normalize_frame(f: u8) -> u8 {
        match f {
            5 => frame::GLOBAL,
            6 => frame::RELATIVE,
            11 => frame::TERRAIN,
            x => x,
        }
    }

    pub fn to_wire(&self, seq: u16, sys: u8, comp: u8) -> Result<MISSION_ITEM_INT_DATA, MissionError> {
        let command = MavCmd::from_u16(self.command).ok_or(MissionError::UnknownCommand(self.command))?;
        let frame = MavFrame::from_u8(self.frame).ok_or(MissionError::UnknownFrame(self.frame))?;
        Ok(MISSION_ITEM_INT_DATA {
            param1: self.params[0],
            param2: self.params[1],
            param3: self.params[2],
            param4: self.params[3],
            x: (self.lat * 1e7).round() as i32,
            y: (self.lon * 1e7).round() as i32,
            z: self.alt,
            seq,
            command,
            target_system: sys,
            target_component: comp,
            frame,
            current: 0,
            autocontinue: self.autocontinue as u8,
            ..Default::default()
        })
    }

    pub fn from_wire(d: &MISSION_ITEM_INT_DATA) -> Self {
        Self {
            command: d.command as u16,
            frame: Self::normalize_frame(d.frame as u8),
            params: [d.param1, d.param2, d.param3, d.param4],
            lat: d.x as f64 / 1e7,
            lon: d.y as f64 / 1e7,
            alt: d.z,
            autocontinue: d.autocontinue != 0,
        }
    }

    /// Legacy float MISSION_ITEM (some vehicles still answer MISSION_REQUEST with it).
    pub fn from_wire_float(d: &MISSION_ITEM_DATA) -> Self {
        Self {
            command: d.command as u16,
            frame: Self::normalize_frame(d.frame as u8),
            params: [d.param1, d.param2, d.param3, d.param4],
            lat: d.x as f64,
            lon: d.y as f64,
            alt: d.z,
            autocontinue: d.autocontinue != 0,
        }
    }

    pub fn to_wire_float(w: &MISSION_ITEM_INT_DATA) -> MISSION_ITEM_DATA {
        MISSION_ITEM_DATA {
            param1: w.param1,
            param2: w.param2,
            param3: w.param3,
            param4: w.param4,
            x: w.x as f32 / 1e7,
            y: w.y as f32 / 1e7,
            z: w.z,
            seq: w.seq,
            command: w.command,
            target_system: w.target_system,
            target_component: w.target_component,
            frame: w.frame,
            current: w.current,
            autocontinue: w.autocontinue,
            mission_type: w.mission_type,
        }
    }
}

/// ArduPilot's seq-0 home item.
pub fn home_item(home: GeoPoint) -> MissionItem {
    MissionItem { frame: frame::GLOBAL, ..MissionItem::waypoint(home.lat, home.lon, home.alt, frame::GLOBAL) }
}

#[cfg(test)]
mod tests {
    /// The commands Easy-mode templates generate must all pass wire validation.
    #[test]
    fn easy_template_commands_are_valid() {
        let mk = |command, frame, lat, lon, alt| MissionItem { command, frame, params: [0.0; 4], lat, lon, alt, autocontinue: true };
        let items = [
            mk(cmd::TAKEOFF, frame::RELATIVE, 0.0, 0.0, 30.0),
            mk(cmd::DO_CHANGE_SPEED, frame::MISSION, 0.0, 0.0, 0.0),
            mk(cmd::DO_SET_ROI, frame::RELATIVE, 23.8, 90.4, 0.0),
            mk(cmd::DO_SET_ROI, frame::MISSION, 0.0, 0.0, 0.0), // ArduPilot ROI reset
            mk(197, frame::MISSION, 0.0, 0.0, 0.0),             // PX4 DO_SET_ROI_NONE
            mk(cmd::LOITER_UNLIM, frame::RELATIVE, 23.8, 90.4, 30.0),
            mk(cmd::LAND, frame::RELATIVE, 23.8, 90.4, 0.0),
            mk(cmd::DO_SET_CAM_TRIGG_DIST, frame::MISSION, 0.0, 0.0, 0.0),
        ];
        for (i, it) in items.iter().enumerate() {
            assert!(it.to_wire(i as u16, 1, 1).is_ok(), "{it:?}");
        }
    }

    use super::*;

    #[test]
    fn wire_roundtrip_keeps_precision() {
        let it = MissionItem { params: [5.0, 0.0, 0.0, f32::NAN], ..MissionItem::waypoint(23.810_331_2, 90.412_521_9, 50.0, frame::RELATIVE) };
        let w = it.to_wire(3, 1, 1).unwrap();
        assert_eq!((w.x, w.y, w.seq), (238_103_312, 904_125_219, 3));
        let back = MissionItem::from_wire(&w);
        assert!((back.lat - it.lat).abs() < 1e-7 && (back.lon - it.lon).abs() < 1e-7);
        assert_eq!(back.command, cmd::WAYPOINT);
        assert_eq!(back.frame, frame::RELATIVE);
    }

    #[test]
    fn int_frames_normalised() {
        assert_eq!(MissionItem::normalize_frame(6), frame::RELATIVE);
        assert_eq!(MissionItem::normalize_frame(11), frame::TERRAIN);
    }

    #[test]
    fn unknown_command_rejected() {
        assert!(matches!(MissionItem::new(65000).to_wire(0, 1, 1), Err(MissionError::UnknownCommand(65000))));
    }
}
