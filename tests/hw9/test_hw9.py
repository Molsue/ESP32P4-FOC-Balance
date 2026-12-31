"""Host-only tests. Test vectors never enter the vehicle data directory."""
import os
from pathlib import Path
import re
import runpy
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SEL = ROOT / "firmware/balance-hw9/main"
BASE = ROOT / "firmware/balance/main"
decode = runpy.run_path(str(ROOT / "hw09/ASSIST6/capture.py"))["decode"]
sys.path.insert(0, str(ROOT / "hw09/ASSIST6"))
from prepare_runs import prepare


def reject(lines):
    try:
        list(decode(lines))
    except ValueError:
        return
    raise AssertionError("Bad dump accepted")


def main():
    # Deliberate HW9 hooks are the only differences allowed against ASSIST6.
    text = (SEL / "controller.c").read_text(encoding="utf-8")
    assert re.sub(r"\n// HW9 begin\n.*?// HW9 end", "", text, flags=re.S) == (
        BASE / "control.c").read_text(encoding="utf-8")
    cc = os.getenv("CC", "gcc")
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / ("hw9.exe" if os.name == "nt" else "hw9")
        args = [cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-I", str(BASE),
                "-I", str(SEL), str(SEL / "controller.c"), str(SEL / "experiment.c"),
                str(Path(__file__).with_name("test_experiment.c")), "-lm", "-o", str(exe)]
        subprocess.run(args, check=True)
        subprocess.run([exe], check=True)
        print("PASS controller parity, interlocks, limits, buffer, default pulse lock")
        for mask in range(4):
            for warmup in (0, 120, 280, 605):
                raw = subprocess.check_output([exe, "trace", str(mask), str(warmup)],
                                              text=True).splitlines()
                tables = {key: data for key, _, data in decode(raw)}
                assert "trial" not in tables and "baseline" not in tables
                rows = tables.get("startup_diagnostic", [])
                if rows:
                    count = int(rows[-1][0]) + 1
                    assert len(rows) == min(280, count) and int(rows[0][0]) == 0
                    if count > 280:
                        assert rows[119][0] == "119" and int(rows[120][0]) == count-160
                    reject(raw[:1] + raw[2:])
                    reject([s.replace(",151,", ",153,") for s in raw])
                    reject([s for s in raw if not s.startswith("H9DEND,")])
                if mask:
                    assert int(rows[-1][-1]) == mask and rows[-1][-2] == "0"
                    assert rows[-2][-2] == "3"
                    assert tables["metadata"][0][-1] == "stall"
        print("PASS HW9.2 M1/M2/both stall, trigger PWM mask, startup, wrap, CRC and empty dump")
        subprocess.run(args + ["-DH9_PULSE_MRAD_S=100"], check=True)
        for mode in range(6):
            raw = subprocess.check_output([exe, str(mode)], text=True).splitlines()
            tables = list(decode(raw))
            assert tables[-1][0] == ("trial" if mode else "baseline")
            print("PASS synthetic profile", mode, len(tables[-1][2]), "samples")
            reject(raw[:-1])
            reject(raw[1:])
            reject(raw[:3] + raw[4:])
            reject(raw + raw)
            reject(raw[:-1] + [raw[-1].split(",")[0] + "," + str(len(raw)-3) + ",00000000"])
            changed = raw.copy()
            changed[3] = changed[3].replace("0.005000", "0.005001")
            reject(changed)
            bad = subprocess.check_output([exe, str(mode), "current"], text=True).splitlines()
            assert list(decode(bad))[-1][0] == ("trial" if mode else "baseline")
            assert tables[-1][1][-1] == "phase_peak_ma"
        print("PASS sequence, CRC, truncation, duplicate detection and fault trace retention")
        paths = []
        for mode in range(1, 6):
            for rep in range(4 if mode == 5 else 3):
                path = Path(tmp) / f"synthetic_{mode}_{rep}.log"
                path.write_bytes(subprocess.check_output([exe, str(mode), "stop", str(rep)]))
                paths.append(path)
        assert not prepare(paths[:2], Path(tmp) / "incomplete")
        assert prepare(paths[:12], Path(tmp) / "sine")
        assert prepare(paths, Path(tmp) / "validation")
        try:
            prepare(paths[:2] * 2, Path(tmp) / "bad")
        except ValueError as problem:
            assert "duplicate" in str(problem)
        else:
            raise AssertionError("Repeated source accepted")
        print("PASS MATLAB indexing and duplicate rejection. Temporary test data only.")


if __name__ == "__main__":
    main()
