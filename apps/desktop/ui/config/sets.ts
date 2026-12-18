import type { TuneGroup } from "../tuning/sets";

export interface ConfigTab {
  id: string;
  label: string;
  groups: TuneGroup[];
}

const servo = (n: number): TuneGroup => ({
  title: `Output ${n}`,
  params: [`SERVO${n}_FUNCTION`, `SERVO${n}_MIN`, `SERVO${n}_TRIM`, `SERVO${n}_MAX`, `SERVO${n}_REVERSED`],
});
const serial = (n: number): TuneGroup => ({ title: `Serial ${n}`, params: [`SERIAL${n}_PROTOCOL`, `SERIAL${n}_BAUD`, `SERIAL${n}_OPTIONS`] });

/** Plain parameter pages. Parameters a firmware doesn't have are skipped, so one table serves Copter, Plane and Rover. */
export const CONFIG_TABS: ConfigTab[] = [
  {
    id: "battery", label: "Battery",
    groups: [
      { title: "Monitor", hint: "Set the monitor type and capacity first; calibrate voltage/current multipliers against a multimeter.", params: ["BATT_MONITOR", "BATT_CAPACITY", "BATT_VOLT_PIN", "BATT_CURR_PIN", "BATT_VOLT_MULT", "BATT_AMP_PERVLT", "BATT_AMP_OFFSET"] },
      { title: "Warning levels", params: ["BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_LOW_MAH", "BATT_CRT_MAH", "BATT_LOW_TIMER"] },
      { title: "Failsafe action", params: ["BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "BATT_FS_VOLTSRC"] },
      { title: "Motor voltage compensation", params: ["MOT_BAT_VOLT_MAX", "MOT_BAT_VOLT_MIN", "MOT_BAT_CURR_MAX"] },
    ],
  },
  {
    id: "failsafe", label: "Failsafe",
    groups: [
      { title: "Radio (throttle) failsafe", params: ["FS_THR_ENABLE", "FS_THR_VALUE", "THR_FAILSAFE", "THR_FS_VALUE", "FS_SHORT_ACTN", "FS_SHORT_TIMEOUT", "FS_LONG_ACTN", "FS_LONG_TIMEOUT"] },
      { title: "Ground station failsafe", params: ["FS_GCS_ENABLE", "FS_GCS_ENABL", "FS_GCS_TIMEOUT"] },
      { title: "Other failsafes", params: ["FS_EKF_ACTION", "FS_EKF_THRESH", "FS_CRASH_CHECK", "FS_VIBE_ENABLE", "FS_DR_ENABLE"] },
      { title: "Return to launch", params: ["RTL_ALT", "RTL_ALT_FINAL", "RTL_LOIT_TIME", "RTL_SPEED", "RTL_CLIMB_MIN", "RTL_CONE_SLOPE", "LAND_SPEED", "LAND_SPEED_HIGH", "LAND_ALT_LOW"] },
    ],
  },
  {
    id: "arming", label: "Arming",
    groups: [
      { title: "Pre-arm checks", hint: "Leave checks on. Skipping them is for bench tests only.", params: ["ARMING_CHECK", "ARMING_SKIPCHK", "ARMING_OPTIONS", "ARMING_REQUIRE", "ARMING_ACCTHRESH"] },
      { title: "Arm / disarm", params: ["ARMING_RUDDER", "DISARM_DELAY", "MOT_SPIN_ARM"] },
    ],
  },
  {
    id: "fence", label: "Geofence",
    groups: [
      { title: "Fence", params: ["FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION", "FENCE_ALT_MAX", "FENCE_ALT_MIN", "FENCE_RADIUS", "FENCE_MARGIN", "FENCE_AUTOENABLE", "FENCE_RET_ALT", "FENCE_RET_RALLY"] },
    ],
  },
  {
    id: "motors", label: "Frame / motors",
    groups: [
      { title: "Frame", hint: "Changing the frame needs a reboot.", params: ["FRAME_CLASS", "FRAME_TYPE", "Q_FRAME_CLASS", "Q_FRAME_TYPE"] },
      { title: "Motor output", params: ["MOT_PWM_TYPE", "MOT_PWM_MIN", "MOT_PWM_MAX", "MOT_SPIN_MIN", "MOT_SPIN_MAX", "MOT_SPIN_ARM", "MOT_THST_EXPO", "MOT_SLEW_UP_TIME", "MOT_SLEW_DN_TIME", "MOT_HOVER_LEARN"] },
      { title: "Throttle", params: ["THR_MIN", "THR_MAX", "TRIM_THROTTLE", "PILOT_THR_FILT", "PILOT_THR_BHV"] },
    ],
  },
  {
    id: "sensors", label: "Sensors",
    groups: [
      { title: "GPS", params: ["GPS_TYPE", "GPS_TYPE2", "GPS_AUTO_CONFIG", "GPS_GNSS_MODE", "GPS_RATE_MS", "GPS_MIN_ELEV"] },
      { title: "Compass", params: ["COMPASS_ENABLE", "COMPASS_USE", "COMPASS_USE2", "COMPASS_ORIENT", "COMPASS_AUTODEC", "COMPASS_DEC", "COMPASS_LEARN"] },
      { title: "Orientation & EKF", params: ["AHRS_ORIENTATION", "AHRS_EKF_TYPE", "EK3_ENABLE", "EK2_ENABLE", "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_POSZ", "EK3_SRC1_YAW"] },
      { title: "Rangefinder", params: ["RNGFND1_TYPE", "RNGFND1_MIN_CM", "RNGFND1_MAX_CM", "RNGFND1_ORIENT", "RNGFND1_PIN"] },
    ],
  },
  {
    id: "notch", label: "Notch / vibration",
    groups: [
      { title: "Harmonic notch filter", hint: "Removes motor noise from the gyro. Find the noise frequency in Log Viewer > Vibration FFT (it can stage these values for you), then fly again and check the peak dropped.", params: ["INS_HNTCH_ENABLE", "INS_HNTCH_MODE", "INS_HNTCH_REF", "INS_HNTCH_FREQ", "INS_HNTCH_BW", "INS_HNTCH_ATT", "INS_HNTCH_HMNCS", "INS_HNTCH_OPTS", "INS_HNTCH_FM_RAT"] },
      { title: "Second notch", params: ["INS_HNTC2_ENABLE", "INS_HNTC2_MODE", "INS_HNTC2_REF", "INS_HNTC2_FREQ", "INS_HNTC2_BW", "INS_HNTC2_ATT", "INS_HNTC2_HMNCS", "INS_HNTC2_OPTS"] },
      { title: "Record raw sensor data for the FFT", hint: "Set the mask to 1 and reboot; then hover for 30 s. Turn it off again afterwards: it makes big logs.", params: ["INS_LOG_BAT_MASK", "INS_LOG_BAT_OPT", "INS_LOG_BAT_CNT", "INS_LOG_BAT_LGIN", "INS_LOG_BAT_LGCT", "INS_RAW_LOG_OPT"] },
      { title: "Gyro and accelerometer filters", params: ["INS_GYRO_FILTER", "INS_ACCEL_FILTER", "INS_GYRO_RATE", "INS_FAST_SAMPLE"] },
      { title: "On-board FFT (needs a supporting board)", params: ["FFT_ENABLE", "FFT_MINHZ", "FFT_MAXHZ", "FFT_SAMP_MODE", "FFT_WINDOW_SIZE", "FFT_SNR_REF", "FFT_THR_REF"] },
      { title: "Vibration failsafe", params: ["FS_VIBE_ENABLE"] },
    ],
  },
  {
    id: "rangefinder", label: "Rangefinder",
    groups: [
      { title: "Rangefinder 1", hint: "Pick the type first and reboot to see the rest. Check the reading on the dashboard before trusting it for landing.", params: ["RNGFND1_TYPE", "RNGFND1_ORIENT", "RNGFND1_MIN_CM", "RNGFND1_MAX_CM", "RNGFND1_MIN", "RNGFND1_MAX", "RNGFND1_PIN", "RNGFND1_SCALING", "RNGFND1_OFFSET", "RNGFND1_FUNCTION", "RNGFND1_ADDR", "RNGFND1_GNDCLEAR", "RNGFND1_STOP_PIN", "RNGFND1_RMETRIC", "RNGFND1_SETTLE", "RNGFND1_POS_X", "RNGFND1_POS_Y", "RNGFND1_POS_Z"] },
      { title: "Rangefinder 2", params: ["RNGFND2_TYPE", "RNGFND2_ORIENT", "RNGFND2_MIN_CM", "RNGFND2_MAX_CM", "RNGFND2_ADDR", "RNGFND2_GNDCLEAR"] },
      { title: "Use during landing", params: ["RNGFND_LANDING", "SURFTRAK_DEPTH", "RNGFND_FILT", "PLND_ENABLED", "PLND_TYPE"] },
    ],
  },
  {
    id: "flow", label: "Optical flow",
    groups: [
      { title: "Sensor", hint: "Needs a rangefinder too. Set the type, reboot, then set the position offsets from the centre of the vehicle (metres, X forward, Y right, Z down).", params: ["FLOW_TYPE", "FLOW_ORIENT_YAW", "FLOW_FXSCALER", "FLOW_FYSCALER", "FLOW_POS_X", "FLOW_POS_Y", "FLOW_POS_Z", "FLOW_ADDR"] },
      { title: "Use in the position estimate", hint: "To fly without GPS set the horizontal velocity source to Optical Flow (5) and the position source to None.", params: ["EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_POSZ", "EK3_SRC1_VELZ", "EK3_SRC1_YAW", "EK3_FLOW_USE", "EK3_SRC_OPTIONS", "EK3_FLOW_DELAY", "EK3_RNG_USE_HGT"] },
    ],
  },
  {
    id: "airspeed", label: "Airspeed",
    groups: [
      { title: "Sensor", params: ["ARSPD_TYPE", "ARSPD_BUS", "ARSPD_PIN", "ARSPD_USE", "ARSPD_RATIO", "ARSPD_AUTOCAL", "ARSPD_OFFSET", "ARSPD_SKIP_CAL", "ARSPD_TUBE_ORDER", "ARSPD_PRIMARY", "ARSPD_PSI_RANGE", "ARSPD_OPTIONS"] },
      { title: "Second sensor", params: ["ARSPD2_TYPE", "ARSPD2_BUS", "ARSPD2_PIN", "ARSPD2_USE", "ARSPD2_RATIO", "ARSPD2_AUTOCAL", "ARSPD2_OFFSET"] },
      { title: "Speed limits (plane)", params: ["ARSPD_FBW_MIN", "ARSPD_FBW_MAX", "AIRSPEED_MIN", "AIRSPEED_MAX", "AIRSPEED_CRUISE", "TRIM_ARSPD_CM", "STALL_PREVENTION"] },
    ],
  },
  {
    id: "parachute", label: "Parachute",
    groups: [
      { title: "Parachute", hint: "Test on the bench with the props off. After enabling, assign an RC switch to function 21 (Parachute release) on the Switches page.", params: ["CHUTE_ENABLED", "CHUTE_TYPE", "CHUTE_SERVO_ON", "CHUTE_SERVO_OFF", "CHUTE_ALT_MIN", "CHUTE_DELAY_MS", "CHUTE_CRT_SINK", "CHUTE_OPTIONS"] },
    ],
  },
  {
    id: "compass", label: "Compass order",
    groups: [
      { title: "Which compass is used first", hint: "Compasses are tried in priority order. Move the one you trust (usually the external one on the GPS) to Priority 1. A value of 0 means empty; the ID is read from the Compass calibration page.", params: ["COMPASS_PRIO1_ID", "COMPASS_PRIO2_ID", "COMPASS_PRIO3_ID"] },
      { title: "Detected compasses", params: ["COMPASS_DEV_ID", "COMPASS_DEV_ID2", "COMPASS_DEV_ID3", "COMPASS_DEV_ID4", "COMPASS_DEV_ID5", "COMPASS_DEV_ID6", "COMPASS_DEV_ID7", "COMPASS_DEV_ID8"] },
      { title: "Use and mounting", params: ["COMPASS_USE", "COMPASS_USE2", "COMPASS_USE3", "COMPASS_EXTERNAL", "COMPASS_EXTERN2", "COMPASS_EXTERN3", "COMPASS_ORIENT", "COMPASS_ORIENT2", "COMPASS_ORIENT3", "COMPASS_AUTODEC", "COMPASS_DEC", "COMPASS_ENABLE", "COMPASS_LEARN", "COMPASS_OFFS_MAX", "COMPASS_MOT_TYPE"] },
    ],
  },
  {
    id: "gps", label: "GPS",
    groups: [
      { title: "Receivers", hint: "Type 1 = auto-detect. With two receivers choose how to pick the better one.", params: ["GPS1_TYPE", "GPS_TYPE", "GPS2_TYPE", "GPS_TYPE2", "GPS_AUTO_SWITCH", "GPS_PRIMARY", "GPS_BLEND_MASK", "GPS_BLEND_TC", "GPS_AUTO_CONFIG", "GPS_RATE_MS", "GPS_RATE_MS2", "GPS_GNSS_MODE", "GPS_GNSS_MODE2", "GPS_SBAS_MODE", "GPS_MIN_ELEV", "GPS_SAVE_CFG", "GPS_DELAY_MS", "GPS_DELAY_MS2"] },
      { title: "Where the antennas are (metres from the centre of mass)", params: ["GPS1_POS_X", "GPS1_POS_Y", "GPS1_POS_Z", "GPS_POS1_X", "GPS_POS1_Y", "GPS_POS1_Z", "GPS2_POS_X", "GPS2_POS_Y", "GPS2_POS_Z", "GPS_POS2_X", "GPS_POS2_Y", "GPS_POS2_Z"] },
      { title: "RTK / moving base", params: ["GPS_INJECT_TO", "GPS_RTK_MASK", "GPS_DRV_OPTIONS", "GPS_MB1_TYPE", "GPS_MB1_OFS_X", "GPS_MB1_OFS_Y", "GPS_MB1_OFS_Z"] },
    ],
  },
  {
    id: "osd", label: "OSD",
    groups: [
      { title: "On-screen display", hint: "Set the type and reboot. Screens are laid out from the OSD page of a ground station that supports it; here you control the switching and units.", params: ["OSD_TYPE", "OSD_TYPE2", "OSD_CHAN", "OSD_SW_METHOD", "OSD_OPTIONS", "OSD_UNITS", "OSD_FONT", "OSD_V_OFFSET", "OSD_H_OFFSET", "OSD_CELL_COUNT", "OSD_MSG_TIME", "OSD_ARM_SCR", "OSD_FS_SCR", "OSD_BTN_DELAY"] },
      { title: "Screen 1", params: ["OSD1_ENABLE", "OSD1_CHAN_MIN", "OSD1_CHAN_MAX", "OSD1_TXT_RES"] },
      { title: "Warnings", params: ["OSD_W_RSSI", "OSD_W_NSAT", "OSD_W_BATVOLT", "OSD_W_AVGCELLV", "OSD_W_RESTVOLT", "OSD_W_TERR", "OSD_W_DIST", "OSD_W_FLTIME"] },
    ],
  },
  {
    id: "heli", label: "Helicopter",
    groups: [
      { title: "Swashplate", hint: "Setup order: swash type, servo directions, collective range, then the rotor speed controller.", params: ["H_SW_TYPE", "H_SW_COL_DIR", "H_SW_LIN_SVO", "H_SW_H3_ENABLE", "H_SW_H3_SV1_POS", "H_SW_H3_SV2_POS", "H_SW_H3_SV3_POS", "H_SW_H3_PHANG", "H_CYC_MAX", "H_CYC_FILT_HZ"] },
      { title: "Collective", params: ["H_COL_MIN", "H_COL_MID", "H_COL_MAX", "H_COL_ANG_MIN", "H_COL_ANG_MAX", "H_COL_LAND_MIN", "H_COL_ZERO_THRST", "H_COL_HOVER", "H_COLYAW"] },
      { title: "Rotor speed controller", params: ["H_RSC_MODE", "H_RSC_SETPOINT", "H_RSC_IDLE", "H_RSC_CRITICAL", "H_RSC_RAMP_TIME", "H_RSC_RUNUP_TIME", "H_RSC_THRCRV_0", "H_RSC_THRCRV_25", "H_RSC_THRCRV_50", "H_RSC_THRCRV_75", "H_RSC_THRCRV_100", "H_RSC_SLEWRATE", "H_RSC_CLDWN_TIME"] },
      { title: "Tail rotor", params: ["H_TAIL_TYPE", "H_TAIL_SPEED", "H_GYR_GAIN", "H_GYR_GAIN_ACRO", "H_FLYBAR_MODE", "H_DCP_SCALER", "H_DCP_TRIM", "H_DCP_YAW", "H_SV_MAN", "H_OFFSET_ANG"] },
      { title: "Heli tuning", params: ["ATC_HOVR_ROL_TRM", "ATC_PIRO_COMP", "IM_STAB_COL_1", "IM_STAB_COL_2", "IM_STAB_COL_3", "IM_STAB_COL_4", "IM_ACRO_COL_EXP"] },
    ],
  },
  {
    id: "payload", label: "Gimbal / camera",
    groups: [
      { title: "Gimbal (mount 1)", hint: "Set the mount type first and reboot; then use the Payload page to aim it.", params: ["MNT1_TYPE", "MNT1_PITCH_MIN", "MNT1_PITCH_MAX", "MNT1_YAW_MIN", "MNT1_YAW_MAX", "MNT1_RC_RATE", "MNT1_DEFLT_MODE", "MNT_TYPE", "MNT_ANGMIN_TIL", "MNT_ANGMAX_TIL"] },
      { title: "Camera trigger", params: ["CAM1_TYPE", "CAM1_DURATION", "CAM1_TRIGG_DIST", "CAM1_INTRVAL_MIN", "CAM1_SERVO_ON", "CAM1_SERVO_OFF", "CAM_TRIGG_TYPE", "CAM_DURATION", "CAM_TRIGG_DIST"] },
    ],
  },
  {
    id: "aux", label: "Switches",
    groups: [
      { title: "Aux function switches", hint: "Pick what each spare RC channel does (e.g. 7 = Save waypoint, 9 = camera, 31 = motor emergency stop).", params: ["RC5_OPTION", "RC6_OPTION", "RC7_OPTION", "RC8_OPTION", "RC9_OPTION", "RC10_OPTION", "RC11_OPTION", "RC12_OPTION"] },
      { title: "Radio", params: ["RC_OPTIONS", "RC_SPEED", "RC_PROTOCOLS", "THR_DZ", "RCMAP_ROLL", "RCMAP_PITCH", "RCMAP_THROTTLE", "RCMAP_YAW"] },
    ],
  },
  { id: "servo", label: "Servo outputs", groups: [1, 2, 3, 4, 5, 6, 7, 8].map(servo) },
  { id: "serial", label: "Serial ports", groups: [1, 2, 3, 4, 5, 6].map(serial) },
];
