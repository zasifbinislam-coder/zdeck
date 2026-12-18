/** Which parameters each tuning tab edits. Missing ones (other firmware versions) are skipped. */
export interface TuneGroup {
  title: string;
  hint?: string;
  params: string[];
}
export interface TuneTab {
  id: string;
  label: string;
  /** PID_TUNING axis for the live graph, if the vehicle streams one. */
  axis?: "roll" | "pitch" | "yaw" | "accz";
  /** GCS_PID_MASK bit for that axis. */
  maskBit?: number;
  groups: TuneGroup[];
}

export const COPTER_TABS: TuneTab[] = [
  {
    id: "roll", label: "Roll", axis: "roll", maskBit: 1,
    groups: [
      { title: "Rate controller", hint: "How hard the drone fights roll rotation. Raise P until it oscillates, then back off ~25%.", params: ["ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D", "ATC_RAT_RLL_FF", "ATC_RAT_RLL_FLTD", "ATC_RAT_RLL_FLTE"] },
      { title: "Angle controller", params: ["ATC_ANG_RLL_P"] },
    ],
  },
  {
    id: "pitch", label: "Pitch", axis: "pitch", maskBit: 2,
    groups: [
      { title: "Rate controller", params: ["ATC_RAT_PIT_P", "ATC_RAT_PIT_I", "ATC_RAT_PIT_D", "ATC_RAT_PIT_FF", "ATC_RAT_PIT_FLTD", "ATC_RAT_PIT_FLTE"] },
      { title: "Angle controller", params: ["ATC_ANG_PIT_P"] },
    ],
  },
  {
    id: "yaw", label: "Yaw", axis: "yaw", maskBit: 4,
    groups: [
      { title: "Rate controller", params: ["ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "ATC_RAT_YAW_D", "ATC_RAT_YAW_FF", "ATC_RAT_YAW_FLTE"] },
      { title: "Angle controller", params: ["ATC_ANG_YAW_P"] },
    ],
  },
  {
    id: "alt", label: "Altitude", axis: "accz", maskBit: 8,
    groups: [
      { title: "Vertical acceleration", params: ["PSC_ACCZ_P", "PSC_ACCZ_I", "PSC_ACCZ_D", "PSC_ACCZ_FF"] },
      { title: "Vertical speed / position", params: ["PSC_VELZ_P", "PSC_VELZ_I", "PSC_VELZ_D", "PSC_POSZ_P"] },
      { title: "Hover", hint: "Throttle that holds altitude. Learned automatically if MOT_HOVER_LEARN is on.", params: ["MOT_THST_HOVER", "MOT_HOVER_LEARN"] },
    ],
  },
  {
    id: "pos", label: "Position",
    groups: [
      { title: "Horizontal position", params: ["PSC_POSXY_P", "PSC_VELXY_P", "PSC_VELXY_I", "PSC_VELXY_D"] },
      { title: "Speeds", params: ["WPNAV_SPEED", "WPNAV_SPEED_UP", "WPNAV_SPEED_DN", "WPNAV_ACCEL", "LOIT_SPEED", "LOIT_ACC_MAX", "LOIT_BRK_ACCEL"] },
    ],
  },
];

export const PLANE_TABS: TuneTab[] = [
  {
    id: "roll", label: "Roll", axis: "roll", maskBit: 1,
    groups: [{ title: "Roll controller", params: ["RLL2SRV_P", "RLL2SRV_I", "RLL2SRV_D", "RLL_RATE_FF", "RLL2SRV_TCONST", "RLL2SRV_RMAX", "RLL_RATE_P", "RLL_RATE_I", "RLL_RATE_D"] }],
  },
  {
    id: "pitch", label: "Pitch", axis: "pitch", maskBit: 2,
    groups: [{ title: "Pitch controller", params: ["PTCH2SRV_P", "PTCH2SRV_I", "PTCH2SRV_D", "PTCH_RATE_FF", "PTCH2SRV_TCONST", "PTCH2SRV_RLL", "PTCH_RATE_P", "PTCH_RATE_I", "PTCH_RATE_D"] }],
  },
  {
    id: "yaw", label: "Yaw", axis: "yaw", maskBit: 4,
    groups: [{ title: "Yaw damper", params: ["YAW2SRV_SLIP", "YAW2SRV_INT", "YAW2SRV_DAMP", "YAW_RATE_P", "YAW_RATE_I", "YAW_RATE_FF"] }],
  },
  {
    id: "speed", label: "Speed / height",
    groups: [
      { title: "TECS", params: ["TECS_CLMB_MAX", "TECS_SINK_MIN", "TECS_SINK_MAX", "TECS_TIME_CONST", "TECS_THR_DAMP", "TECS_INTEG_GAIN", "TECS_PTCH_DAMP"] },
      { title: "Speeds", params: ["ARSPD_FBW_MIN", "ARSPD_FBW_MAX", "TRIM_ARSPD_CM", "TRIM_THROTTLE", "THR_MAX", "THR_MIN"] },
    ],
  },
];
