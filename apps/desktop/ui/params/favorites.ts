import { useCallback, useEffect, useState } from "react";

const KEY = "gcs.paramFavorites";

function load(): Set<string> {
  try {
    return new Set<string>(JSON.parse(localStorage.getItem(KEY) ?? "[]"));
  } catch {
    return new Set();
  }
}

/** Starred parameters, kept per machine (not per vehicle: PID names are the same across drones). */
export function useFavorites() {
  const [favs, setFavs] = useState<Set<string>>(load);
  useEffect(() => {
    try {
      localStorage.setItem(KEY, JSON.stringify([...favs]));
    } catch {
      /* private mode */
    }
  }, [favs]);
  const toggle = useCallback(
    (name: string) =>
      setFavs((f) => {
        const n = new Set(f);
        n.has(name) ? n.delete(name) : n.add(name);
        return n;
      }),
    [],
  );
  return { favs, toggle };
}
