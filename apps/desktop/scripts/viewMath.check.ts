import assert from "node:assert/strict";
import { clampView, fmtTime, fmtValue, panView, rangeOf, resolvePreset, PRESETS, tickStep, ticks, valueAt, zoomView } from "../ui/logs/viewMath.ts";

const ok = (n: string) => console.log("ok", n);

// zoom keeps the anchor fixed and stays inside the log
{
  const v = zoomView([0, 100], 25, 2, 0, 100);
  assert.deepEqual(v, [12.5, 62.5]);
  assert.equal((25 - v[0]) / (v[1] - v[0]), 0.25);
  assert.deepEqual(zoomView([0, 100], 0, 0.5, 0, 100), [0, 100], "cannot zoom out past the whole log");
  const tiny = zoomView([10, 10.1], 10.05, 100, 0, 100);
  assert.ok(tiny[1] - tiny[0] >= 0.05 - 1e-12);
  ok("zoom");
}
// pan clamps at the ends
{
  assert.deepEqual(panView([10, 20], -50, 0, 100), [0, 10]);
  assert.deepEqual(panView([80, 90], 50, 0, 100), [90, 100]);
  assert.deepEqual(clampView([-5, 200], 0, 100), [0, 100]);
  ok("pan");
}
// ticks are round numbers inside the view
{
  assert.equal(tickStep(100, 10), 10);
  assert.equal(tickStep(1, 5), 0.2);
  assert.deepEqual(ticks(0, 10, 5), [0, 2, 4, 6, 8, 10]);
  assert.deepEqual(ticks(0.3, 1.1, 4), [0.4, 0.6, 0.8, 1]);
  assert.equal(fmtTime(83.5, 30), "84s");
  assert.equal(fmtTime(3.25, 4), "3.25s");
  assert.equal(fmtTime(135, 500), "2:15");
  ok("ticks");
}
// cursor lookup
{
  const p: [number, number][] = [[1, 10], [2, 20], [3, 30]];
  assert.equal(valueAt(p, 0.5), null);
  assert.equal(valueAt(p, 2), 20);
  assert.equal(valueAt(p, 2.9), 20);
  assert.equal(valueAt(p, 99), 30);
  assert.equal(valueAt([], 1), null);
  assert.equal(fmtValue(0.123456), "0.1235");
  assert.equal(fmtValue(12345.6), "12346");
  assert.equal(fmtValue(null), "–");
  assert.deepEqual(rangeOf([[0, 5], [1, 5]], [0, 1]), [4, 6]);
  assert.deepEqual(rangeOf([[0, 5]], [10, 20]), [0, 1]);
  ok("lookup");
}
// presets drop fields the log lacks and pick a real instance
{
  const have = new Set(["ATT.Roll", "ATT.Pitch", "BAT.Volt", "BAT.Curr"]);
  const has = (m: string, f: string) => have.has(`${m}.${f}`);
  const inst = (m: string) => (m === "BAT" ? [1] : []);
  const att = resolvePreset(PRESETS[0].traces, has, inst);
  assert.deepEqual(att.map((t) => t.field), ["Roll", "Pitch"]);
  const bat = resolvePreset(PRESETS.find((p) => p.label === "Battery")!.traces, has, inst);
  assert.deepEqual(bat.map((t) => t.instance), [1, 1], "instance 0 is missing, the log's own instance is used");
  ok("presets");
}
console.log("all ok");
