"""Check the actual C speed reference, not a simulated vehicle response."""
from pathlib import Path
import math
import os
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "hw09/ASSIST6"))
from capture import decode

main = root / "firmware/balance-hw9/main"
with tempfile.TemporaryDirectory() as temp:
    exe = Path(temp) / ("center.exe" if os.name == "nt" else "center")
    subprocess.run([os.getenv("CC", "gcc"), "-std=c11", "-Wall", "-Wextra",
                    "-Werror", "-O2", "-DH9_CENTER_TEST=1", "-I", main,
                    "-I", root / "firmware/balance/main", main / "controller.c",
                    main / "experiment.c", Path(__file__).with_name("test_experiment.c"),
                    "-lm", "-o", exe], check=True)
    for mode, mm in [(6, 2.5), (7, 5.0)]:
        log = subprocess.check_output([exe, str(mode)], text=True)
        tables = {name: [dict(zip(fields, row)) for row in rows]
                  for name, fields, rows in decode(log.splitlines())}
        meta = tables["metadata"][0]
        assert meta["kind"] == "stroke" and meta["status"] == "complete"
        assert float(meta["freq_Hz"]) == 0.5 and len(tables["trial"]) == 3701
        pos, peak, v = [0.0], 0.0, 0.0
        for j, sample in enumerate(tables["trial"]):
            if j:
                pos.append(pos[-1] + 0.005*v)
            v = 1000*float(sample["vref_mps"])
            assert float(sample["domega_radps"]) == 0
            if j <= 400 or j >= 3200:
                assert v == 0
            if 600 <= j < 3000:
                assert abs(v-mm*math.pi*math.sin(math.pi*(j/200-3))) < 0.0001
            peak = max(peak, abs(v))
        assert abs(peak-math.pi*mm) < 0.0001 and peak < 20
        for j in range(13):
            assert abs(pos[600+200*j] - (-1)**(j+1)*mm) < 0.001
        assert abs(pos[-1]) < 0.001 and max(map(abs,pos)) <= mm+0.001
        print(f"PASS mode {mode}: {peak:.5f} mm/s, {min(pos):.6f} to "
              f"{max(pos):.6f} mm, end {pos[-1]:.6f} mm, 3701 frames")
