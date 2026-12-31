"""Rebuild MATLAB input from explicitly selected HW9 raw logs, offline only."""
import argparse
import csv
import hashlib
from collections import Counter
from pathlib import Path
from capture import decode


def save(path, rows):
    with path.open("x", encoding="utf-8", newline="") as f:
        csv.writer(f).writerows(rows)


def prepare(paths, dest):
    groups = Counter()
    files = {}
    hashes = set()
    pulse = set()
    amplitudes = {}
    partial = [["source", "kind", "Hz", "samples", "status", "stop"]]
    index = [["kind", "file", "freq_Hz", "start_s", "end_s"]]
    sources = [["file", "sha256_raw", "source", "amplitude", "width_ms", "gap_ms"]]
    for path in paths:
        raw = path.read_bytes()
        tables = {name: (fields, rows) for name, fields, rows in
                  decode(raw.decode("utf-8-sig", "replace").splitlines())}
        kind, hz, amp, width, gap, status, stop = tables["metadata"][1][0]
        if "trial" not in tables:
            continue
        # Centered travel trials have a distinct timing window and input shape.
        if status != "complete" or kind == "stroke":
            head, rows = tables["trial"]
            name = f"other_{len(partial):03d}.csv"
            files[name] = [head, *rows]
            partial.append([str(path), kind, hz, len(rows), status, stop])
            continue
        f = float(hz)
        fields, rows = tables["trial"]
        key = hashlib.sha256(repr(rows).encode("ascii")).digest()
        if key in hashes:
            raise ValueError(f"{path}: duplicate sample sequence")
        hashes.add(key)
        if kind == "pulse":
            pulse.add((amp, width, gap))
            if len(pulse) != 1 or groups[f] >= 4:
                raise ValueError("Select four pulses with identical settings")
            start, end = 0, float(rows[-1][0])
        else:
            if amplitudes.setdefault(f, amp) != amp:
                raise ValueError(f"Mixed amplitudes at {f} Hz")
            start, end = 2 + 2 / f, 2 + 6 / f
        groups[f] += 1
        name = f"{kind}_{round(f*1000)}mHz_{groups[f]:02}.csv"
        files[name] = [fields, *rows]
        index.append([kind, name, f, start, end])
        sources.append([name, hashlib.sha256(raw).hexdigest(), path.parent.name + "/" + path.name,
                        amp, width, gap])
    eligible = {f for f in groups if f and groups[f] >= 3}
    ready = len(eligible) >= 4 and groups[0] in (0, 4)
    dest.mkdir(parents=True, exist_ok=False)
    for name, rows in files.items():
        save(dest / name, rows)
    save(dest / "sources.csv", sources)
    if len(partial)>1:
        save(dest / "other_sessions.csv", partial)
    save(dest / ("runs.csv" if ready else "pending.csv"), index)
    print("Sine counts:", {f: groups[f] for f in (0.5, 0.75, 1.0, 1.5)})
    print("Pulse count:", groups[0], "Output:", dest)
    print("Review trial quality and time windows." if ready else "Incomplete set, no runs.csv.")
    return ready


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True, help="New directory, never overwritten")
    ap.add_argument("logs", nargs="+", type=Path, help="Reviewed logs or folder of reviewed raw.log files")
    args = ap.parse_args()
    logs = []
    for entry in args.logs:
        logs.extend(sorted(entry.rglob("raw.log")) if entry.is_dir() else [entry])
    if not logs:
        ap.error("No raw.log found")
    prepare(logs, args.out)
