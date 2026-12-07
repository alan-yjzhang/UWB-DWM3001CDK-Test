#!/usr/bin/env python3
"""
Record the initiator's USB (J20) stream to a file, and print 1 out of every 10 block lines.

Every byte received is written to the output file unchanged (JSON text lines and binary CIR
frames together), so the file can be replayed later with the other scripts, e.g.
    python cir_plot_block.py --file raw_20261207_101500.bin

While recording, every 10th {"Block":...} line is printed so you can see ranging is running, plus
a short status line (bytes saved, block lines, CIR frames).

Usage:
  pip install pyserial
  python save_raw.py --port COM5                         # file name from date/time
  python save_raw.py --port COM5 --out test1.bin
  python save_raw.py --port COM5 --every 20              # print 1 of every 20 block lines
  python save_raw.py --port COM5 --duration 60           # stop after 60 s
Ctrl+C stops; the file is flushed and closed.
"""
import argparse
import struct
import time

MAGIC = b"\xffCIR"
CIR_HEADER_LEN = 64          # see Src/UWB/cir_capture.h
CIR_SAMPLE_BYTES = 6


class StreamWatcher:
    """Splits the stream into text lines and CIR frames, only to count and print; never alters data."""

    def __init__(self):
        self.buf = bytearray()
        self.n_blocks = 0
        self.n_cir = 0

    def feed(self, data):
        """Return the list of complete text lines found in data (CIR frames are skipped and counted)."""
        self.buf += data
        lines = []
        buf = self.buf
        while True:
            i = buf.find(MAGIC)
            if i < 0:
                nl = buf.rfind(b"\n")        # keep a possible partial magic after the last line
                if nl >= 0:
                    lines += bytes(buf[:nl]).decode(errors="ignore").splitlines()
                    del buf[:nl + 1]
                break
            if i > 0:
                lines += bytes(buf[:i]).decode(errors="ignore").splitlines()
                del buf[:i]
            if len(buf) < CIR_HEADER_LEN:
                break
            n = struct.unpack_from("<H", buf, 4)[0]
            if n == 0 or n > 1024:           # not a real frame header: skip this magic and resync
                del buf[:1]
                continue
            total = CIR_HEADER_LEN + CIR_SAMPLE_BYTES * n
            if len(buf) < total:
                break
            del buf[:total]
            self.n_cir += 1
        return [ln.strip() for ln in lines if ln.strip()]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="serial port of the initiator's J20 USB, e.g. COM5")
    ap.add_argument("--baud", type=int, default=115200, help="ignored by USB CDC, kept for the driver")
    ap.add_argument("--out", default=None, help="output file (default raw_YYYYmmdd_HHMMSS.bin)")
    ap.add_argument("--every", type=int, default=10, help="print 1 of every N block lines (default 10)")
    ap.add_argument("--duration", type=float, default=None, help="stop after this many seconds")
    args = ap.parse_args()

    import serial

    out_path = args.out or time.strftime("raw_%Y%m%d_%H%M%S.bin")
    every = max(1, args.every)
    watcher = StreamWatcher()
    n_bytes = 0
    t0 = time.time()
    last_flush = t0

    print(f"recording {args.port} -> {out_path}  (Ctrl+C to stop)")
    with serial.Serial(args.port, args.baud, timeout=0.2) as ser, open(out_path, "wb") as f:
        try:
            while args.duration is None or time.time() - t0 < args.duration:
                data = ser.read(4096)
                if not data:
                    continue
                f.write(data)                     # raw bytes, exactly as received
                n_bytes += len(data)

                for line in watcher.feed(data):
                    if line.startswith('{"Block"'):
                        watcher.n_blocks += 1
                        if (watcher.n_blocks - 1) % every == 0:
                            print(line)
                            print(f"  [{time.time() - t0:7.1f} s] saved {n_bytes / 1e6:.2f} MB, "
                                  f"{watcher.n_blocks} block lines, {watcher.n_cir} CIR frames")
                    elif not line.startswith("{"):
                        pass                      # partial / non-JSON text: saved, not printed
                    else:
                        print(line)               # other JSON messages, e.g. "Session Stopped"

                now = time.time()
                if now - last_flush >= 1.0:       # keep the file current if the PC crashes
                    f.flush()
                    last_flush = now
        except KeyboardInterrupt:
            pass

    dt = time.time() - t0
    print(f"stopped after {dt:.1f} s: {n_bytes} bytes, {watcher.n_blocks} block lines, "
          f"{watcher.n_cir} CIR frames saved to {out_path}")


if __name__ == "__main__":
    main()
