// Builds the "full parameter tree": names are split at "_" so ATC_RAT_RLL_P sits under ATC > RAT > RLL.
// Pure (no imports of React or the API), so scripts/paramTree.check.ts can run it under plain node.

export interface TreeRow {
  name: string;
  status?: string;
}

export interface TNode<R extends TreeRow = TreeRow> {
  /** Full prefix, e.g. "ATC_RAT". Unique; "" is the root. */
  path: string;
  /** What the tree shows: "RAT", or "RAT_RLL" after single-child chains were merged. */
  label: string;
  children: TNode<R>[];
  /** Parameters that live directly on this node (their last name token is the leaf label). */
  rows: R[];
  /** Parameters in this whole subtree. */
  count: number;
  /** Modified (staged / failed) parameters in this whole subtree. */
  dirty: number;
}

export const MISC = "(other)";

function tokens(name: string): string[] {
  return name.split("_").filter((t) => t.length > 0);
}

/** The tree path a parameter hangs on: every token but the last. A one-token name goes under MISC. */
export function parentPath(name: string): string {
  const t = tokens(name);
  return t.length <= 1 ? MISC : t.slice(0, -1).join("_");
}

/** The label shown for a parameter inside its node: the last token. */
export function leafLabel(name: string): string {
  const t = tokens(name);
  return t.length === 0 ? name : t[t.length - 1];
}

export function buildTree<R extends TreeRow>(rows: R[]): TNode<R> {
  const root: TNode<R> = { path: "", label: "", children: [], rows: [], count: 0, dirty: 0 };
  const byPath = new Map<string, TNode<R>>([["", root]]);
  const ensure = (path: string): TNode<R> => {
    const hit = byPath.get(path);
    if (hit) return hit;
    const cut = path.lastIndexOf("_");
    const parent = ensure(cut < 0 ? "" : path.slice(0, cut));
    const node: TNode<R> = { path, label: cut < 0 ? path : path.slice(cut + 1), children: [], rows: [], count: 0, dirty: 0 };
    parent.children.push(node);
    byPath.set(path, node);
    return node;
  };
  for (const r of rows) ensure(parentPath(r.name)).rows.push(r);

  const finish = (n: TNode<R>): void => {
    n.children.sort((a, b) => a.label.localeCompare(b.label));
    n.rows.sort((a, b) => a.name.localeCompare(b.name));
    for (const c of n.children) finish(c);
    n.count = n.rows.length + n.children.reduce((s, c) => s + c.count, 0);
    n.dirty = n.rows.filter((r) => r.status !== undefined && r.status !== "clean").length + n.children.reduce((s, c) => s + c.dirty, 0);
  };
  finish(root);
  return compress(root);
}

/** A node with one child and no parameters of its own adds a click and no information: merge them. */
function compress<R extends TreeRow>(n: TNode<R>): TNode<R> {
  let node = n;
  while (node.path !== "" && node.rows.length === 0 && node.children.length === 1) {
    const only = node.children[0];
    node = { ...only, label: `${node.label}_${only.label}` };
  }
  return { ...node, children: node.children.map((c) => compress(c)) };
}

/** Every parameter in the subtree, by name. */
export function subtreeRows<R extends TreeRow>(n: TNode<R>): R[] {
  const out: R[] = [];
  const walk = (x: TNode<R>) => {
    out.push(...x.rows);
    x.children.forEach(walk);
  };
  walk(n);
  return out.sort((a, b) => a.name.localeCompare(b.name));
}

export function findNode<R extends TreeRow>(root: TNode<R>, path: string): TNode<R> | null {
  if (root.path === path) return root;
  for (const c of root.children) {
    // paths are prefixes: only descend where it can match
    if (path === c.path || path.startsWith(c.path + "_")) {
      const hit = findNode(c, path);
      if (hit) return hit;
    }
  }
  return null;
}

/**
 * The node a parameter is shown under after compression (its own parent path may have been merged
 * into a longer one). Null if the parameter is not in the tree.
 */
export function nodeOf<R extends TreeRow>(root: TNode<R>, name: string): TNode<R> | null {
  const stack: TNode<R>[] = [root];
  while (stack.length) {
    const n = stack.pop()!;
    if (n.rows.some((r) => r.name === name)) return n;
    stack.push(...n.children);
  }
  return null;
}

/** Paths from the root down to `path`, so the tree can expand everything above a selection. */
export function ancestors<R extends TreeRow>(root: TNode<R>, path: string): string[] {
  const out: string[] = [];
  const walk = (n: TNode<R>): boolean => {
    if (n.path === path) return true;
    for (const c of n.children) {
      if (walk(c)) {
        if (n.path !== "") out.push(n.path);
        return true;
      }
    }
    return false;
  };
  walk(root);
  return out.reverse();
}
