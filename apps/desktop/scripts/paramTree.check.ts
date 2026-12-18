import { ancestors, buildTree, findNode, leafLabel, nodeOf, parentPath, subtreeRows, type TreeRow } from "../ui/params/paramTree.ts";
let bad = 0;
const eq = (n: string, a: unknown, b: unknown) => {
  const ok = JSON.stringify(a) === JSON.stringify(b);
  if (!ok) bad++;
  console.log(ok ? "ok  " : "FAIL", n, ok ? "" : `got ${JSON.stringify(a)} want ${JSON.stringify(b)}`);
};
const mk = (...names: string[]): (TreeRow & { status: string })[] => names.map((name) => ({ name, status: "clean" }));
eq("parent/leaf", [parentPath("ATC_RAT_RLL_P"), leafLabel("ATC_RAT_RLL_P"), parentPath("SYSID"), leafLabel("SYSID")], ["ATC_RAT_RLL", "P", "(other)", "SYSID"]);
const rows = mk("ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_PIT_P", "ATC_ACCEL_R_MAX", "FS_THR", "FS_THR_ENABLE", "FS_THR_VALUE", "SYSID", "BATT_MONITOR", "BATT2_MONITOR");
const t = buildTree(rows);
eq("top level", t.children.map((c) => c.label), ["(other)", "ATC", "BATT", "BATT2", "FS"]);
eq("total count", t.count, 10);
const atc = findNode(t, "ATC")!;
eq("ATC subtree", [atc.count, atc.children.map((c) => c.label)], [4, ["ACCEL_R", "RAT"]]);
eq("ATC_RAT has two leaves-groups", findNode(t, "ATC_RAT")!.children.map((c) => c.label), ["PIT", "RLL"]);
eq("FS_THR is a parameter under FS, FS_THR_* under FS_THR", [findNode(t, "FS")!.rows.map((r) => r.name), findNode(t, "FS_THR")!.rows.map((r) => r.name)], [["FS_THR"], ["FS_THR_ENABLE", "FS_THR_VALUE"]]);
eq("subtreeRows is sorted and complete", subtreeRows(atc).map((r) => r.name), ["ATC_ACCEL_R_MAX", "ATC_RAT_PIT_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_P"]);
// compression: A_B_C_D with nothing else -> one node "A_B_C" under root, no empty A and A_B
const lone = buildTree(mk("XA_XB_XC_XD"));
eq("single chain is merged", [lone.children.length, lone.children[0].label, lone.children[0].path], [1, "XA_XB_XC", "XA_XB_XC"]);
eq("nodeOf finds the merged node", nodeOf(lone, "XA_XB_XC_XD")?.path, "XA_XB_XC");
// compressed child under a branching parent keeps a joined label
const mixed = buildTree(mk("GPS_TYPE", "GPS_AUTO_CONFIG_X", "GPS_AUTO_CONFIG_Y"));
eq("merged label below a branch", findNode(mixed, "GPS")!.children.map((c) => c.label), ["AUTO_CONFIG"]);
eq("ancestors to a deep node", ancestors(t, "ATC_RAT_RLL"), ["ATC", "ATC_RAT"]);
// dirty counts bubble up
const d = buildTree([{ name: "ATC_RAT_RLL_P", status: "staged" }, { name: "ATC_RAT_RLL_I", status: "clean" }, { name: "ATC_ACCEL_R_MAX", status: "failed" }]);
eq("dirty counts bubble up", [d.dirty, findNode(d, "ATC")!.dirty, findNode(d, "ATC_RAT_RLL")!.dirty], [2, 2, 1]);
// odd names
const odd = buildTree(mk("_LEADING", "TRAIL_", "A__B", ""));
eq("odd names never crash and are all kept", odd.count, 4);
eq("empty input", buildTree([]).count, 0);
console.log(bad ? `\n${bad} FAILED` : "\nall ok");
process.exit(bad ? 1 : 0);
