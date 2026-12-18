//! Parameter metadata (descriptions, ranges, units, enum values, defaults).
//!
//! Sources:
//! * PX4: `parameters.xml` (built with the firmware; `<parameter name=.. type=.. default=..>`).
//! * ArduPilot: `apm.pdef.xml` (https://autotest.ardupilot.org/Parameters/<Vehicle>/apm.pdef.xml;
//!   `<param name="ArduCopter:FOO" humanName=.. documentation=..><field name="Range">..`).
use super::value::ParamType;
use super::ParamError;
use quick_xml::events::{BytesStart, Event};
use quick_xml::Reader;
use serde::Serialize;
use std::collections::HashMap;

#[derive(Debug, Clone, Default, Serialize)]
pub struct ParamMeta {
    pub name: String,
    pub display_name: Option<String>,
    pub description: String,
    pub long_description: String,
    /// PX4 metadata group (e.g. "Battery Calibration").
    pub group: Option<String>,
    pub units: Option<String>,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub increment: Option<f64>,
    pub default: Option<f64>,
    pub ptype: Option<ParamType>,
    pub values: Vec<(f64, String)>,
    /// Bit index → label, for bitmask parameters (shown as checkboxes).
    pub bits: Vec<(u8, String)>,
    pub read_only: bool,
    pub reboot_required: bool,
}

#[derive(Debug, Default)]
pub struct ParamMetaDb {
    map: HashMap<String, ParamMeta>,
}

#[derive(Clone, Copy, PartialEq)]
enum TextTarget {
    None,
    ShortDesc,
    LongDesc,
    Min,
    Max,
    Unit,
    Increment,
}

impl ParamMetaDb {
    pub fn get(&self, name: &str) -> Option<&ParamMeta> {
        self.map.get(name)
    }
    pub fn len(&self) -> usize {
        self.map.len()
    }
    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }
    pub fn iter(&self) -> impl Iterator<Item = &ParamMeta> {
        self.map.values()
    }

    /// Parses either PX4 `parameters.xml` or ArduPilot `apm.pdef.xml` (auto-detected).
    pub fn from_xml(xml: &str) -> Result<Self, ParamError> {
        let mut reader = Reader::from_str(xml);
        reader.trim_text(true);

        let mut db = Self::default();
        let mut group: Option<String> = None;
        let mut cur: Option<ParamMeta> = None;
        let mut target = TextTarget::None;
        let mut field: Option<String> = None;
        let mut value_code: Option<f64> = None;

        loop {
            let ev = reader.read_event().map_err(|e| ParamError::Xml(format!("{e} at byte {}", reader.buffer_position())))?;
            match ev {
                Event::Start(ref e) | Event::Empty(ref e) => {
                    let empty = matches!(ev, Event::Empty(_));
                    match e.name().as_ref() {
                        b"group" => group = attr(e, b"name"),
                        b"parameter" => {
                            // PX4
                            let name = attr(e, b"name").unwrap_or_default();
                            cur = Some(ParamMeta {
                                name,
                                group: group.clone(),
                                default: attr(e, b"default").and_then(|d| d.parse().ok()),
                                ptype: attr(e, b"type").and_then(|t| ParamType::from_px4_xml(&t)),
                                reboot_required: attr(e, b"reboot_required").as_deref() == Some("true"),
                                ..Default::default()
                            });
                        }
                        b"param" => {
                            // ArduPilot: vehicle-specific params are prefixed "ArduCopter:".
                            let raw = attr(e, b"name").unwrap_or_default();
                            let name = raw.rsplit(':').next().unwrap_or(&raw).to_string();
                            cur = Some(ParamMeta {
                                name,
                                display_name: attr(e, b"humanName"),
                                description: attr(e, b"documentation").unwrap_or_default(),
                                ..Default::default()
                            });
                        }
                        b"field" => field = attr(e, b"name"),
                        b"value" => value_code = attr(e, b"code").and_then(|c| c.parse().ok()),
                        b"short_desc" => target = TextTarget::ShortDesc,
                        b"long_desc" => target = TextTarget::LongDesc,
                        b"min" => target = TextTarget::Min,
                        b"max" => target = TextTarget::Max,
                        b"unit" => target = TextTarget::Unit,
                        b"increment" => target = TextTarget::Increment,
                        _ => {}
                    }
                    if empty && matches!(e.name().as_ref(), b"parameter" | b"param") {
                        db.insert(cur.take());
                    }
                }
                Event::Text(t) => {
                    let Some(m) = cur.as_mut() else { continue };
                    let text = t.unescape().map_err(|e| ParamError::Xml(e.to_string()))?.into_owned();
                    if let Some(f) = &field {
                        apply_ardupilot_field(m, f, &text);
                    } else if let Some(code) = value_code {
                        m.values.push((code, text));
                    } else {
                        match target {
                            TextTarget::ShortDesc => m.description = text,
                            TextTarget::LongDesc => m.long_description = text,
                            TextTarget::Min => m.min = text.parse().ok(),
                            TextTarget::Max => m.max = text.parse().ok(),
                            TextTarget::Unit => m.units = Some(text),
                            TextTarget::Increment => m.increment = text.parse().ok(),
                            TextTarget::None => {}
                        }
                    }
                }
                Event::End(e) => match e.name().as_ref() {
                    b"parameter" | b"param" => db.insert(cur.take()),
                    b"field" => field = None,
                    b"value" => value_code = None,
                    b"group" => group = None,
                    _ => target = TextTarget::None,
                },
                Event::Eof => break,
                _ => {}
            }
        }
        Ok(db)
    }

    fn insert(&mut self, m: Option<ParamMeta>) {
        if let Some(m) = m.filter(|m| !m.name.is_empty()) {
            self.map.insert(m.name.clone(), m);
        }
    }
}

fn attr(e: &BytesStart, key: &[u8]) -> Option<String> {
    e.attributes()
        .flatten()
        .find(|a| a.key.as_ref() == key)
        .and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()))
}

fn apply_ardupilot_field(m: &mut ParamMeta, field: &str, text: &str) {
    match field {
        "Range" => {
            let mut it = text.split_whitespace().filter_map(|s| s.parse().ok());
            m.min = it.next();
            m.max = it.next();
        }
        "Units" => m.units = Some(text.to_string()),
        "Increment" => m.increment = text.parse().ok(),
        "ReadOnly" => m.read_only = text.eq_ignore_ascii_case("true"),
        "RebootRequired" => m.reboot_required = text.eq_ignore_ascii_case("true"),
        // "0:Roll,1:Pitch,2:Yaw"
        "Bitmask" => {
            for pair in text.split(',') {
                if let Some((c, label)) = pair.split_once(':') {
                    if let Ok(c) = c.trim().parse::<u8>() {
                        m.bits.push((c, label.trim().to_string()));
                    }
                }
            }
        }
        // Older pdef format: "0:Disabled,1:Enabled"
        "Values" => {
            for pair in text.split(',') {
                if let Some((c, label)) = pair.split_once(':') {
                    if let Ok(c) = c.trim().parse() {
                        m.values.push((c, label.trim().to_string()));
                    }
                }
            }
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn px4_xml() {
        let xml = r#"<?xml version="1.0"?><parameters><version>3</version>
          <group name="Battery Calibration">
            <parameter default="4.05" name="BAT1_V_CHARGED" type="FLOAT">
              <short_desc>Full cell voltage</short_desc><long_desc>Long &amp; detailed</long_desc>
              <min>0.0</min><max>5.0</max><unit>V</unit>
            </parameter>
            <parameter default="0" name="COM_RC_IN_MODE" type="INT32" reboot_required="true">
              <short_desc>RC input mode</short_desc>
              <values><value code="0">RC only</value><value code="1">Joystick only</value></values>
            </parameter>
          </group></parameters>"#;
        let db = ParamMetaDb::from_xml(xml).unwrap();
        let b = db.get("BAT1_V_CHARGED").unwrap();
        assert_eq!(b.default, Some(4.05));
        assert_eq!(b.ptype, Some(ParamType::F32));
        assert_eq!(b.max, Some(5.0));
        assert_eq!(b.long_description, "Long & detailed");
        assert_eq!(b.group.as_deref(), Some("Battery Calibration"));
        let c = db.get("COM_RC_IN_MODE").unwrap();
        assert!(c.reboot_required);
        assert_eq!(c.values.len(), 2);
        assert_eq!(c.values[1].1, "Joystick only");
    }

    #[test]
    fn ardupilot_pdef() {
        let xml = r#"<paramfile><vehicles><parameters name="ArduCopter">
          <param humanName="Eeprom format version" name="ArduCopter:FORMAT_VERSION" documentation="Internal" user="Advanced">
            <field name="ReadOnly">True</field>
          </param></parameters></vehicles>
          <libraries><parameters name="BATT_">
          <param humanName="Battery monitoring" name="BATT_MONITOR" documentation="Controls enabling monitoring" user="Standard">
            <field name="RebootRequired">True</field>
            <values><value code="0">Disabled</value><value code="4">Analog Voltage and Current</value></values>
          </param>
          <param humanName="Motor spin armed" name="MOT_SPIN_ARM" documentation="Spin when armed">
            <field name="Range">0.0 0.2</field><field name="Units">%</field>
          </param></parameters></libraries></paramfile>"#;
        let db = ParamMetaDb::from_xml(xml).unwrap();
        assert!(db.get("FORMAT_VERSION").unwrap().read_only);
        let b = db.get("BATT_MONITOR").unwrap();
        assert!(b.reboot_required);
        assert_eq!(b.values[1], (4.0, "Analog Voltage and Current".to_string()));
        assert_eq!(b.display_name.as_deref(), Some("Battery monitoring"));
        let m = db.get("MOT_SPIN_ARM").unwrap();
        assert_eq!((m.min, m.max), (Some(0.0), Some(0.2)));
    }
}
