"""Integration test between portable firmware, synthetic serial transport and Python."""
from pathlib import Path
import os
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hw09/ASSIST6"))
from download import Reader, download, validate
MAIN = ROOT / "firmware/balance-hw9/main"


def main():
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)
        exe = path / ("test.exe" if os.name == "nt" else "test")
        image = path / "simulated.bin"
        subprocess.run([os.getenv("CC", "gcc"), "-std=c11", "-O2", "-Wall", "-Wextra",
                        "-Werror", "-I", MAIN, "-I", ROOT / "firmware/balance/main",
                        MAIN / "archive.c", MAIN / "experiment.c",
                        Path(__file__).with_name("test_archive.c"), "-lm", "-o", exe], check=True)
        subprocess.run([exe, image], check=True)

        class Simulated:
            def __init__(self):
                self.data = b""
                self.requests = 0

            @property
            def in_waiting(self):
                return min(93, len(self.data))

            def read(self, count):
                front, self.data = self.data[:count], self.data[count:]
                return front

            def write(self, cmd):
                self.requests += 1
                self.data = subprocess.check_output([exe, "read", image], input=cmd.lstrip())

        port = Simulated()
        client = Reader(port)
        listing = client.catalogue()
        assert set(listing) == {2, 3, 4}
        root = path / "received"
        for i in listing:
            download(client, root, i, listing[i])
        requests = port.requests
        download(client, root, 2, listing[2])
        assert requests == port.requests
        assert len(list(root.glob("*/trial.csv"))) == len(list(root.glob("*/baseline.csv"))) == 1
        assert len(list(root.glob("*/startup_diagnostic.csv"))) == 3
        good = next(root.glob("hw9_02*/raw.log")).read_bytes()
        assert good == client.fetch(2, listing[2][0])
        for bad in (good[:-12],good.replace(b"peak_mA=230",b"peak_mA=231")):
            try:
                validate(bad, 2, listing[2])
            except ValueError:
                continue
            raise AssertionError("Accepted a broken transfer")
        port.write(b"H9GET 0\nH9GET 22\nH9GET -1\nH9GET 1\nERASE\nARM\n")
        assert port.data.count(b"H9ERR") == 4 and port.data.count(b"IGNORED") == 2
        damaged = bytearray(image.read_bytes())
        damaged[192 * 1024 + 256] ^= 1
        image.write_bytes(damaged)
        try:
            client.fetch(2, listing[2][0])
        except ValueError as exc:
            assert "H9ERR,data" in str(exc)
        else:
            raise AssertionError("Accepted a broken flash record")
        print("PASS reboot, catalogue, serial replay, CRC, incomplete trials, resume and flash corruption")


if __name__ == "__main__":
    main()
