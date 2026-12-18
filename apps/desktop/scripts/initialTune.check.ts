import { calculate, validate, CHEMISTRIES } from "../ui/tuning/initialTune.ts";
import assert from "node:assert/strict";

const lipo = CHEMISTRIES[0];
const base = { propInches: 9, cells: 4, cellMax: lipo.cellMax, cellMin: lipo.cellMin, vehicle: "copter" as const };
const get = (t: ReturnType<typeof calculate>, n: string) => t.params.find((p) => p.name === n)?.value;

// Hand-computed from the published formulas for a 9" prop on 4S LiPo.
const t = calculate(base);
assert.equal(get(t, "ATC_ACCEL_Y_MAX"), 27900);           // 36000-8100
assert.equal(get(t, "ACRO_YAW_P"), 3.1);                  // .5*27900/4500
assert.equal(get(t, "INS_GYRO_FILTER"), 46);              // 289.22*9^-0.838 = 46.0
assert.equal(get(t, "ATC_RAT_RLL_FLTD"), 23);
assert.equal(get(t, "ATC_RAT_YAW_FLTE"), 2);
assert.equal(get(t, "MOT_THST_EXPO"), 0.58);              // .15686*ln9+.23693
assert.equal(get(t, "MOT_BAT_VOLT_MAX"), 16.8);
assert.equal(get(t, "MOT_BAT_VOLT_MIN"), 13.2);
assert.equal(get(t, "BATT_LOW_VOLT"), 14.4);
assert.equal(get(t, "BATT_CRT_VOLT"), 14);
assert.equal(get(t, "BATT_ARM_VOLT"), 14.7);              // .3 + 14.4
assert.ok((get(t, "ATC_ACCEL_P_MAX") ?? 0) >= 10000);
console.log("ok  numbers 9in 4S");

// Small and big props stay inside the floors / caps.
const small = calculate({ ...base, propInches: 3 });
assert.equal(get(small, "ATC_ACCEL_Y_MAX"), 33300);
assert.equal(get(small, "INS_GYRO_FILTER"), 115);
const big = calculate({ ...base, propInches: 40 });
assert.equal(get(big, "ATC_ACCEL_Y_MAX"), 8000);          // floor
assert.equal(get(big, "INS_GYRO_FILTER"), 20);            // floor
assert.equal(get(big, "ATC_RAT_RLL_FLTD"), 10);           // floor
assert.ok((get(big, "MOT_THST_EXPO") ?? 9) <= 0.8);
console.log("ok  floors and caps");

// T-Motor option.
const tm = calculate({ ...base, tmotor: true });
assert.equal(get(tm, "MOT_THST_EXPO"), 0.2);
assert.equal(get(tm, "MOT_PWM_MAX"), 1940);
assert.equal(get(t, "MOT_PWM_MAX"), undefined);
console.log("ok  tmotor");

// QuadPlane names, old firmware names, parameters the vehicle lacks.
const qp = calculate({ ...base, vehicle: "quadplane" });
assert.equal(get(qp, "Q_A_ACCEL_Y_MAX"), 27900);
assert.equal(get(qp, "Q_M_THST_EXPO"), 0.58);
assert.ok(qp.afterFlight[0].includes("Q_A_THR_MIX_MAN"));
const old = calculate({ ...base, has: (n) => !n.includes("ACCEL_") && !n.includes("D_ACC") && !n.includes("FLT") && !n.startsWith("FENCE") });
assert.equal(get(old, "ATC_ACC_Y_MAX"), 279);
assert.equal(get(old, "ATC_RAT_YAW_FILT"), 2);
assert.ok(old.afterFlight[1].includes("ACCZ_P"));
const news = calculate({ ...base, has: () => true });
assert.ok(news.afterFlight[1].includes("D_ACC_P"));
const partial = calculate({ ...base, has: (n) => n.startsWith("ATC_") });
assert.ok(partial.skipped.includes("BATT_ARM_VOLT") && !partial.params.some((p) => p.name === "BATT_ARM_VOLT"));
console.log("ok  names by firmware");

// Failsafe extras only on copter.
assert.equal(get(calculate({ ...base, suggestedFailsafes: true }), "FENCE_ALT_MAX"), 120);
assert.equal(get(calculate({ ...base, vehicle: "quadplane", suggestedFailsafes: true }), "FENCE_ALT_MAX"), undefined);
console.log("ok  failsafes");

// Validation.
for (const bad of [{ propInches: 0 }, { propInches: -3 }, { cells: 0 }, { cells: 3.5 }, { cellMin: 4.5 }, { propInches: NaN }]) {
  assert.ok(validate({ ...base, ...bad }), JSON.stringify(bad));
  assert.throws(() => calculate({ ...base, ...bad }));
}
assert.equal(validate(base), null);
console.log("ok  validation");
console.log("all ok");
