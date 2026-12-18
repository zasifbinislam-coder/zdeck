import { useEffect, useRef, useState } from "react";
import { api, on, type ParamEvent, type ParamRow, type ParamsSummary } from "../api";
import { useToast } from "../components/Toasts";

/**
 * Keeps a local copy of all param rows. Rust emits a small `params-changed` summary (≤10/s);
 * rows are re-fetched only when its version moved, with at most one fetch in flight, so a
 * 1000-param download never floods the webview.
 */
export function useParams() {
  const toast = useToast();
  const [summary, setSummary] = useState<ParamsSummary | null>(null);
  const [rows, setRows] = useState<ParamRow[]>([]);
  const fetching = useRef(false);
  const wanted = useRef(-1);
  const have = useRef(-1);

  useEffect(() => {
    const fetchRows = async () => {
      if (fetching.current) return;
      fetching.current = true;
      try {
        while (have.current !== wanted.current) {
          const target = wanted.current;
          const r = await api.paramRows();
          have.current = target;
          setRows(r);
        }
      } catch {
        setRows([]); // not connected
      } finally {
        fetching.current = false;
      }
    };

    const offSummary = on<ParamsSummary>("params-changed", (s) => {
      setSummary(s);
      wanted.current = s.version;
      fetchRows();
    });
    let writeOk = 0;
    let flushTimer: ReturnType<typeof setTimeout> | null = null;
    const offEvents = on<ParamEvent>("param-event", (e) => {
      switch (e.type) {
        case "DownloadComplete":
          toast("ok", `Downloaded ${e.received} parameters`);
          break;
        case "DownloadIncomplete":
          toast("warn", `Parameter download incomplete: ${e.received}/${e.total} (${e.missing.length} missing). Use Refresh to retry.`);
          break;
        case "WriteOk":
          // Batch: one toast per commit, not per parameter.
          writeOk++;
          if (flushTimer) clearTimeout(flushTimer);
          flushTimer = setTimeout(() => {
            toast("ok", `Wrote ${writeOk} parameter${writeOk === 1 ? "" : "s"}`);
            writeOk = 0;
          }, 400);
          break;
        case "WriteFailed":
          toast("error", `${e.name}: ${e.reason}`);
          break;
        case "ReadFailed":
          toast("error", `Could not read ${e.name}`);
          break;
        case "Error":
          toast("error", e.message);
          break;
      }
    });
    return () => {
      offSummary();
      offEvents();
      if (flushTimer) clearTimeout(flushTimer);
    };
  }, [toast]);

  return { summary, rows };
}
