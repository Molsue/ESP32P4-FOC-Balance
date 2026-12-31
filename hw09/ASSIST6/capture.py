"""Read-only acquisition. ASSIST6: CASCADE diagnostics. HW9: checked dumps.
One trial per log. Never sends a command. Opening USB can reset a board.
"""
import argparse
import csv
import math
import zlib
from datetime import datetime
from pathlib import Path

FIELDS = "t_s,vref_mps,domega_radps,wref_l_radps,wref_r_radps,w_l_radps,w_r_radps,pitch_rad,rate_radps,valid".split(",")
RAW_FIELDS = FIELDS[:-1] + ["phase_peak_ma"]
DIAGNOSTIC = ("seq,t_us,theta_rad,theta_ref_rad,pitch_rate_radps,w1_raw,w2_raw,w1_filtered,"
              "w2_filtered,w1_target,w2_target,q1_request,q2_request,q1_cmd,q2_cmd,"
              "stall1_s,stall2_s,phase1_ma,phase2_ma,current_scale,pwm_mask,stall_mask").split(",")


def decode_startup(lines):
    rows = []
    expected, crc, ended = None, 0, False
    for line in lines:
        if line.startswith("H9DBEGIN,"):
            if expected is not None:
                raise ValueError("Multiple HW9.2 diagnostics")
            _, frames, count = line.split(",")
            total, expected = int(frames), int(count)
            if total < 0 or expected != min(total, 280):
                raise ValueError("Unexpected diagnosis length")
        elif line.startswith("H9D,"):
            row = line.split(",")[1:]
            j = len(rows)
            if expected is None or j >= expected or ended or len(row) != len(DIAGNOSTIC):
                raise ValueError("Unexpected HW9.2 row")
            seq = j if j < 120 else total - expected + j
            if int(row[0]) != seq or (rows and int(row[1]) <= int(rows[-1][1])):
                raise ValueError("Diagnostic sequence/time mismatch")
            if not all(math.isfinite(float(x)) for x in row) or any(
                    int(mask) not in range(4) for mask in row[-2:]):
                raise ValueError("Invalid diagnostic data")
            if int(row[-1]) and (int(row[-2]) or seq != total - 1):
                raise ValueError("Inconsistent stall and PWM state")
            crc = zlib.crc32(line.encode("ascii"), crc)
            rows.append(row)
        elif line.startswith("H9DEND,"):
            _, count, checksum = line.split(",")
            if ended or expected != int(count) or len(rows) != expected or crc != int(checksum, 16):
                raise ValueError("Incomplete or corrupted diagnostic trace")
            ended = True
    if expected is not None and not ended:
        raise ValueError("Missing H9DEND")
    return rows


def decode(lines):
    header, diag, trial, count, done = None, [], [], None, False
    meta, crc, trial_fields = None, 0, None
    startup = []
    for raw in lines:
        line = raw.strip()
        if line.startswith("H9D"):
            startup.append(line)
        elif line.startswith("CASCADE us,"):
            if header is not None:
                raise ValueError("Multiple dumps. Split log by trial.")
            header = line[8:].split(",")
        elif line.startswith("C,") and header:
            row = line.split(",")[1:]
            if len(row) != len(header) or not all(math.isfinite(float(v)) for v in row):
                raise ValueError("Corrupted diagnostic record")
            diag.append(row)
        elif line.startswith("H9META,"):
            if meta is not None or count is not None:
                raise ValueError("Multiple H9 sessions. Split by reset.")
            meta = line.split(",")[1:]
            mode, freq, amp, width, gap, status, stop = meta
            if mode not in ("base", "sine", "pulse", "stroke"):
                raise ValueError("Unknown HW9 profile")
        elif line.startswith("H9FLAGS,"):
            continue  # legacy flags preserved verbatim in raw.log
        elif line.startswith("H9BEGIN,"):
            if count is not None or meta is None:
                raise ValueError("Multiple H9 dumps or missing metadata")
            count = int(line.split(",")[1])
            if not 0 < count <= 4200:
                raise ValueError("Unexpected HW9 buffer size")
        elif line.startswith(("H9,", "H94,")):
            prefix, seq, *row = line.split(",")
            fields = RAW_FIELDS if prefix == "H94" else FIELDS
            if trial_fields is not None and fields != trial_fields:
                raise ValueError("Mixed row formats")
            trial_fields = fields
            if count is None or done or int(seq) != len(trial) or len(row) != len(FIELDS):
                raise ValueError("Unexpected H9 sequence or field count")
            if not all(math.isfinite(float(v)) for v in row):
                raise ValueError("Invalid H9 data")
            if trial and float(row[0]) <= float(trial[-1][0]):
                raise ValueError("Non-monotonic device time")
            crc = zlib.crc32(line.encode("ascii"), crc)
            trial.append(row)
        elif line.startswith("H9END,"):
            _, total, checksum = line.split(",")
            if done or not trial or count != len(trial) or count != int(total):
                raise ValueError("Incomplete H9 dump")
            if crc != int(checksum, 16):
                raise ValueError("HW9 checksum mismatch")
            done = True
    if count is not None and not done:
        raise ValueError("H9END missing")
    if startup:
        trace = decode_startup(startup)
        if trace:
            yield "startup_diagnostic", DIAGNOSTIC, trace
    if diag:
        yield "diagnostic_only", header, diag
    if meta:
        yield "metadata", ["kind", "freq_Hz", "amplitude", "width_ms", "gap_ms",
                           "status", "stop"], [meta]
    if done:
        # Data collection is independent of the stop reason. Keep every sample.
        yield ("baseline" if mode == "base" else "trial"), trial_fields, trial


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--log", type=Path)
    src.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()
    folder = Path("captures") / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder.mkdir(parents=True, exist_ok=False)
    path = args.log
    if args.port:
        import serial
        port = serial.Serial(port=None, baudrate=args.baud, timeout=0.5)
        port.dtr = port.rts = False
        port.port = args.port
        path = folder / "raw.log"
        print("Read only. Auto-finish on H9END. Ctrl+C for legacy logs.", path)
        with path.open("xb") as out, port:
            try:
                while True:
                    b = port.readline()
                    if b:
                        out.write(b)
                        out.flush()
                        if not b.startswith((b"H9D,", b"H9,", b"H94,")):
                            print(b.decode("utf-8", "replace"), end="", flush=True)
                        if b.startswith((b"H9END,", b"H9EMPTY")) and b.endswith(b"\n"):
                            break
            except KeyboardInterrupt:
                pass
    with path.open(encoding="utf-8-sig", errors="replace") as f:
        tables = list(decode(f))
    if not tables:
        print("No CASCADE or H9 records. No trial exported.")
    for tag, head, rows in tables:
        dest = folder / (tag + ".csv")
        with dest.open("x", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(head)
            w.writerows(rows)
        print(dest, len(rows), "rows")


if __name__ == "__main__":
    main()
