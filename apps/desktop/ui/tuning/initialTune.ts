/**
 * Initial tune calculator: safe first-flight values from the propeller size and the battery.
 *
 * The formulas follow ArduPilot's "Initial Tuning Parameters" guidance as implemented in
 * Mission Planner's ConfigInitialParams (GPL-3.0). Kept free of UI imports so it can be unit-tested.
 */

export interface BatteryChem { id: string; label: string; cellMax: number; cellMin: number }
export const CHEMISTRIES: BatteryChem[] = [
  { id: "lipo", label: "LiPo", cellMax: 4.2, cellMin: 3.3 },
  { id: "lipohv", label: "LiPo HV", cellMax: 4.35, cellMin: 3.3 },
  { id: "liion", label: "Li-ion", cellMax: 4.1, cellMin: 2.8 },
];

export interface InitialTuneInput {
  propInches: number;
  cells: number;
  cellMax: number;
  cellMin: number;
  /** T-Motor style ESCs/motors: higher thrust expo and a narrower PWM range. */
  tmotor?: boolean;
  /** Also stage conservative battery and geofence failsafes (copter 4.x). */
  suggestedFailsafes?: boolean;
  /** "copter" parameter names (ATC_/MOT_/PSC_) or "quadplane" (Q_A_/Q_M_/Q_P_). */
  vehicle: "copter" | "quadplane";
  /** True if the connected vehicle has this parameter (selects between old and new names). */
  has?: (name: string) => boolean;
}

export interface Suggestion { name: string; value: number; note?: string }
export interface InitialTune {
  params: Suggestion[];
  afterFlight: string[];
  skipped: string[];
}

/** Round to the nearest `step` (MP uses 100). */
const nearest = (v: number, step: number) => Math.round(v / step) * step;
const r = (v: number, d: number) => Number(v.toFixed(d));

export function validate(i: InitialTuneInput): string | null {
  if (!(i.propInches > 0)) return "Propeller size must be larger than zero.";
  if (i.propInches > 60) return "That propeller size is not realistic (inches).";
  if (!(i.cells >= 1) || !Number.isInteger(i.cells)) return "Cell count must be a whole number, at least 1.";
  if (i.cells > 24) return "Cell count is not realistic.";
  if (!(i.cellMax > i.cellMin) || i.cellMin <= 0) return "Cell max voltage must be above cell min voltage.";
  return null;
}

export function calculate(i: InitialTuneInput): InitialTune {
  const err = validate(i);
  if (err) throw new Error(err);
  const p = i.propInches;
  const has = i.has ?? (() => true);
  const A = i.vehicle === "quadplane" ? "Q_A" : "ATC";
  const M = i.vehicle === "quadplane" ? "Q_M" : "MOT";
  const P = i.vehicle === "quadplane" ? "Q_P" : "PSC";

  const accY = Math.max(8000, nearest(-900 * p + 36000, 100));
  const accPR = Math.max(10000, nearest(-2.613267 * p ** 3 + 343.39216 * p ** 2 - 15083.7121 * p + 235771, 100));
  const gyroFilt = Math.max(20, Math.round(289.22 * p ** -0.838));
  const half = Math.max(10, gyroFilt / 2);
  const expo = i.tmotor ? 0.2 : Math.min(r(0.15686 * Math.log(p) + 0.23693, 2), 0.8);
  const n = i.cells;

  const out: Suggestion[] = [];
  const add = (name: string, value: number, note?: string) => out.push({ name, value: r(value, 4), note });

  add("ACRO_YAW_P", (0.5 * accY) / 4500);
  // 4.x names the limits in centidegrees/s/s; older firmware used degrees.
  if (has(`${A}_ACCEL_P_MAX`) || !has(`${A}_ACC_P_MAX`)) {
    add(`${A}_ACCEL_P_MAX`, accPR); add(`${A}_ACCEL_R_MAX`, accPR); add(`${A}_ACCEL_Y_MAX`, accY);
  } else {
    add(`${A}_ACC_P_MAX`, accPR / 100); add(`${A}_ACC_R_MAX`, accPR / 100); add(`${A}_ACC_Y_MAX`, accY / 100);
  }
  if (has(`${A}_RAT_PIT_FLTD`) || !has(`${A}_RAT_PIT_FILT`)) {
    add(`${A}_RAT_PIT_FLTD`, half); add(`${A}_RAT_PIT_FLTE`, 0); add(`${A}_RAT_PIT_FLTT`, half);
    add(`${A}_RAT_RLL_FLTD`, half); add(`${A}_RAT_RLL_FLTE`, 0); add(`${A}_RAT_RLL_FLTT`, half);
    add(`${A}_RAT_YAW_FLTD`, 0); add(`${A}_RAT_YAW_FLTE`, 2); add(`${A}_RAT_YAW_FLTT`, half);
  } else {
    add(`${A}_RAT_PIT_FILT`, half); add(`${A}_RAT_RLL_FILT`, half); add(`${A}_RAT_YAW_FILT`, 2);
  }
  add(`${A}_THR_MIX_MAN`, 0.1);
  add("INS_ACCEL_FILTER", 10);
  add("INS_GYRO_FILTER", gyroFilt);
  add(`${M}_THST_EXPO`, expo);
  add(`${M}_THST_HOVER`, 0.2, "a starting point; the autopilot learns the real value in flight");
  add("BATT_ARM_VOLT", (n - 1) * 0.1 + (i.cellMin + 0.3) * n, "will not arm below this");
  add("BATT_CRT_VOLT", (i.cellMin + 0.2) * n);
  add("BATT_LOW_VOLT", (i.cellMin + 0.3) * n);
  add(`${M}_BAT_VOLT_MAX`, i.cellMax * n);
  add(`${M}_BAT_VOLT_MIN`, i.cellMin * n);
  if (i.tmotor) { add(`${M}_PWM_MIN`, 1100); add(`${M}_PWM_MAX`, 1940); }
  if (i.suggestedFailsafes && i.vehicle === "copter") {
    add("BATT_FS_LOW_ACT", 2, "land when the battery is low");
    add("BATT_FS_CRT_ACT", 1, "return home when the battery is critical");
    add("FENCE_ENABLE", 1); add("FENCE_TYPE", 7); add("FENCE_ACTION", 3);
    add("FENCE_ALT_MAX", 120); add("FENCE_RADIUS", 150);
  }

  const skipped: string[] = [];
  const params = out.filter((s) => (has(s.name) ? true : (skipped.push(s.name), false)));

  const newGains = has(`${P}_D_ACC_P`); // renamed (and 10x smaller) in 4.7
  const hover = `${M}_THST_HOVER`;
  const afterFlight = [
    `Land and disarm, then set ${A}_THR_MIX_MAN to 0.5.`,
    newGains
      ? `Set ${P}_D_ACC_P to 0.1 × ${hover} and ${P}_D_ACC_I to 0.2 × ${hover}.`
      : `Set ${P}_ACCZ_P to ${hover} and ${P}_ACCZ_I to 2 × ${hover}.`,
    "Then run AutoTune, or follow the tuning guide, for the final gains.",
  ];
  return { params, afterFlight, skipped };
}
