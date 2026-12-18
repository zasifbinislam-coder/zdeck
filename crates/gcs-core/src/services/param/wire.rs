//! The only module that touches mavlink-crate param message types. If the crate is upgraded
//! (e.g. `param_id` becoming `CharArray<16>`), fix it here.
use super::value::ParamType;
use mavlink::ardupilotmega::{
    MavMessage, MavParamType, PARAM_REQUEST_LIST_DATA, PARAM_REQUEST_READ_DATA, PARAM_SET_DATA,
};

pub fn id_to_string(id: &[u8; 16]) -> String {
    let end = id.iter().position(|&b| b == 0).unwrap_or(id.len());
    String::from_utf8_lossy(&id[..end]).into_owned()
}

pub fn string_to_id(name: &str) -> [u8; 16] {
    let mut id = [0u8; 16];
    for (dst, src) in id.iter_mut().zip(name.bytes()) {
        *dst = src;
    }
    id
}

pub fn from_mav(t: MavParamType) -> ParamType {
    use MavParamType::*;
    match t {
        MAV_PARAM_TYPE_UINT8 => ParamType::U8,
        MAV_PARAM_TYPE_INT8 => ParamType::I8,
        MAV_PARAM_TYPE_UINT16 => ParamType::U16,
        MAV_PARAM_TYPE_INT16 => ParamType::I16,
        MAV_PARAM_TYPE_UINT32 => ParamType::U32,
        MAV_PARAM_TYPE_INT32 => ParamType::I32,
        MAV_PARAM_TYPE_UINT64 => ParamType::U64,
        MAV_PARAM_TYPE_INT64 => ParamType::I64,
        MAV_PARAM_TYPE_REAL64 => ParamType::F64,
        _ => ParamType::F32,
    }
}

pub fn to_mav(t: ParamType) -> MavParamType {
    use MavParamType::*;
    match t {
        ParamType::U8 => MAV_PARAM_TYPE_UINT8,
        ParamType::I8 => MAV_PARAM_TYPE_INT8,
        ParamType::U16 => MAV_PARAM_TYPE_UINT16,
        ParamType::I16 => MAV_PARAM_TYPE_INT16,
        ParamType::U32 => MAV_PARAM_TYPE_UINT32,
        ParamType::I32 => MAV_PARAM_TYPE_INT32,
        ParamType::U64 => MAV_PARAM_TYPE_UINT64,
        ParamType::I64 => MAV_PARAM_TYPE_INT64,
        ParamType::F32 => MAV_PARAM_TYPE_REAL32,
        ParamType::F64 => MAV_PARAM_TYPE_REAL64,
    }
}

pub fn request_list(sys: u8, comp: u8) -> MavMessage {
    MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA { target_system: sys, target_component: comp })
}

pub fn request_read_by_name(sys: u8, comp: u8, name: &str) -> MavMessage {
    MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index: -1,
        target_system: sys,
        target_component: comp,
        param_id: string_to_id(name),
    })
}

pub fn request_read_by_index(sys: u8, comp: u8, index: u16) -> MavMessage {
    MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index: index as i16,
        target_system: sys,
        target_component: comp,
        param_id: [0; 16],
    })
}

pub fn set(sys: u8, comp: u8, name: &str, raw: f32, t: ParamType) -> MavMessage {
    MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value: raw,
        target_system: sys,
        target_component: comp,
        param_id: string_to_id(name),
        param_type: to_mav(t),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn id_roundtrip() {
        assert_eq!(id_to_string(&string_to_id("MOT_SPIN_ARM")), "MOT_SPIN_ARM");
        // exactly 16 chars: no NUL terminator on the wire
        assert_eq!(id_to_string(&string_to_id("ABCDEFGHIJKLMNOP")), "ABCDEFGHIJKLMNOP");
    }
}
