import { cmdInfo, frameShort, paramSummary } from "./commands";
import type { EditItem } from "./PlanPage";

export function ItemList({
  items,
  selectedId,
  current,
  onSelect,
  onDelete,
  onMove,
  onClearAll,
}: {
  items: EditItem[];
  selectedId: number | null;
  current: number | null;
  onSelect: (id: number) => void;
  onDelete: (id: number) => void;
  onMove: (id: number, dir: -1 | 1) => void;
  onClearAll: () => void;
}) {
  return (
    <section className="item-list">
      <header>
        <b>Mission</b> <span className="n">{items.length} items</span>
        <div className="spacer" />
        <button className="ghost" onClick={onClearAll} disabled={!items.length}>
          New
        </button>
      </header>
      {items.length === 0 ? (
        <div className="empty">Press “+ Add” and click the map, open a file, or read the mission from the vehicle.</div>
      ) : (
        <ol>
          {items.map((it, i) => {
            const info = cmdInfo(it.command);
            return (
              <li key={it.id} className={`${it.id === selectedId ? "sel" : ""} ${i === current ? "cur" : ""}`} onClick={() => onSelect(it.id)}>
                <span className="num">{i + 1}</span>
                <span className={`kind k-${info.short.toLowerCase()}`}>{info.short}</span>
                <span className="desc">
                  {info.name}
                  {info.altitude && (
                    <span className="dim">
                      {" "}
                      · {it.alt} m {frameShort(it.frame)}
                    </span>
                  )}
                  {paramSummary(it) && <span className="dim"> · {paramSummary(it)}</span>}
                </span>
                <span className="row-actions">
                  <button className="ghost" title="Move up" onClick={(e) => (e.stopPropagation(), onMove(it.id, -1))}>
                    ↑
                  </button>
                  <button className="ghost" title="Move down" onClick={(e) => (e.stopPropagation(), onMove(it.id, 1))}>
                    ↓
                  </button>
                  <button className="ghost" title="Delete" onClick={(e) => (e.stopPropagation(), onDelete(it.id))}>
                    ×
                  </button>
                </span>
              </li>
            );
          })}
        </ol>
      )}
    </section>
  );
}
