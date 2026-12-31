"""HW9.3/4 archive client. Only H9LIST and H9GET are sent, never drive/reset/erase.
Disconnect motor power before opening USB. Use one board per output directory.
"""
import argparse
import csv
import re
import sys
import tempfile
import time
import zlib
from pathlib import Path

from capture import decode


class Reader:
    def __init__(self, port):
        self.port = port
        self.rest = bytearray()

    def line(self, deadline):
        while True:
            i = self.rest.find(b"\n")
            if i >= 0:
                raw = bytes(self.rest[:i]).rstrip(b"\r")
                del self.rest[:i + 1]
                if raw.startswith(b"H9ERR,"):
                    raise ValueError(raw.decode("ascii", "replace"))
                return raw
            if len(self.rest) > 2048:
                raise ValueError("UART line too long")
            if time.monotonic() >= deadline:
                raise TimeoutError("No complete HW9 response. Check USB, firmware and disabled state.")
            self.rest.extend(self.port.read(max(1, min(self.port.in_waiting, 4096))))

    def catalogue(self):
        # USB may have reset the MCU. Retry only a read-only listing while booting.
        for _ in range(3):
            self.port.write(b"\nH9LIST\n")
            deadline = time.monotonic() + 4
            try:
                while self.line(deadline) != b"H9LISTBEGIN,1":
                    pass
            except TimeoutError:
                continue
            break
        else:
            raise TimeoutError("No HW9 catalogue. Check power, partition and port.")
        result = {}
        deadline = time.monotonic() + 10
        while True:
            line = self.line(deadline).decode("ascii")
            if line.startswith("H9LISTEND,"):
                if int(line.split(",")[1]) != len(result):
                    raise ValueError("Incomplete catalogue")
                return result
            if line.startswith("H9DIRTY,"):
                print("Skipped uncommitted or damaged slot", line.split(",")[1], file=sys.stderr)
                continue
            item, raw_id, checksum, kind, hz, count, reason, failure, build = line.split(",")
            ident = int(raw_id)
            if (item != "H9ITEM" or not 1 <= ident <= 21 or ident in result or
                    not re.fullmatch("[0-9a-f]{8}", checksum) or kind not in ("base", "sine", "pulse", "stroke")
                    or not 0 <= int(count) <= 4200):
                raise ValueError("Invalid catalogue")
            result[ident] = (checksum, kind, hz, int(count), reason, failure, build)

    def fetch(self, ident, checksum):
        self.port.write(f"H9GET {ident}\n".encode("ascii"))
        deadline = time.monotonic() + 10
        marker = f"H9FILE,{ident},{checksum}".encode("ascii")
        while True:
            line = self.line(deadline)
            if line == marker:
                break
            if line.startswith(b"H9FILE,"):
                raise ValueError("Wrong trial or board changed")
        data = [marker]
        for _ in range(9000):
            line = self.line(time.monotonic() + 5)
            data.append(line)
            if line.startswith(b"H9EOF,"):
                return b"\n".join(data) + b"\n"
        raise ValueError("Too many records")


def validate(raw, ident, item):
    checksum, kind, hz, count, reason, failure, build = item
    lines = raw.decode("ascii").splitlines()
    if len(lines) < 7 or lines[0] != f"H9FILE,{ident},{checksum}":
        raise ValueError("Bad archive marker")
    if not any(lines[1].startswith(f"HW9.{v} id={ident} build={build} OFF {reason} EN=0,0 ") for v in (3, 4)):
        raise ValueError("Mismatched run metadata")
    crc = zlib.crc32("".join(lines[1:-1]).encode("ascii"))
    if lines[-1] != f"H9EOF,{ident},{crc:08x}":
        raise ValueError("Download CRC mismatch")
    if not lines[2].startswith("H9DBEGIN,") or not (
            lines[-2].startswith("H9END,") if count else lines[-2] == "H9EMPTY"):
        raise ValueError("Incomplete archive payload")
    tables = {name: (head, rows) for name, head, rows in decode(lines[1:-1])}
    if "metadata" not in tables:
        raise ValueError("No session metadata")
    meta = tables["metadata"][1][0]
    if meta[:2] != [kind, hz] or meta[-1] != reason or (failure != "-" and meta[-2] != failure):
        raise ValueError("Metadata disagrees with catalogue")
    if sum(len(rows) for name, (_, rows) in tables.items()
           if name in ("baseline", "trial")) != count:
        raise ValueError("Wrong number of experiment samples")
    return tables


def download(client, root, ident, item):
    name = f"hw9_{ident:02d}_{item[0]}"
    dest = root / name
    if dest.exists():
        validate((dest / "raw.log").read_bytes(), ident, item)
        print("Already verified", dest)
        return
    raw = client.fetch(ident, item[0])
    tables = validate(raw, ident, item)
    root.mkdir(parents=True, exist_ok=True)
    # Publish only complete runs. Keep previously downloaded trials on interruption.
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        work = Path(tmp) / name
        work.mkdir()
        (work / "raw.log").write_bytes(raw)
        for tag, (head, rows) in tables.items():
            with (work / (tag + ".csv")).open("x", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(head)
                w.writerows(rows)
        work.rename(dest)
    print("Verified", dest, *tables, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--out", type=Path, default=Path("hw93_downloads"))
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--list", action="store_true", help="List only (default)")
    actions.add_argument("--all", action="store_true", help="Download all missing trials")
    actions.add_argument("--id", type=int, nargs="+", help="Download these trial IDs")
    args = parser.parse_args()
    import serial
    port = serial.Serial(port=None, baudrate=115200, timeout=0.2, write_timeout=2)
    port.dtr = port.rts = False
    port.port = args.port
    with port:
        client = Reader(port)
        items = client.catalogue()
        print("ID CRC mode Hz samples stop failure build")
        for i, info in items.items():
            print(i, *info)
        failed = []
        for i in sorted(items) if args.all else (args.id or []):
            if i not in items:
                parser.error(f"No record {i}")
            try:
                download(client, args.out, i, items[i])
            except ValueError as exc:
                print("Rejected", i, exc, file=sys.stderr)
                failed.append(i)
        if failed:
            raise SystemExit(f"Failed trials: {failed}. No board data were erased.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(f"{exc}. Reconnect with motor power off and repeat the same command.")
