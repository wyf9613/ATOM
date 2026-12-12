"""Observe one manual bench press. Never sends commands to the device."""
import argparse
import csv
from dataclasses import dataclass, field
from pathlib import Path
import time

HEARTBEAT_LIMIT_MS = 350
RUN_STABLE_MS = 300
OBSERVATION_MS = 4000


@dataclass
class Trial:
    boot: str = ""
    seq: int = -1
    device_ms: int = 0
    host_ms: int = 0
    events: dict = field(default_factory=dict)
    last: tuple = (0, 0, 0)

    def receive(self, line, now):
        fields = line.strip().split(",")
        if len(fields) != 7 or fields[0] != "BP1":
            return "BAD_FRAME"
        boot = fields[1]
        try:
            int(boot, 16)
            seq, ticks, tool, panel, run = map(int, fields[2:])
        except ValueError:
            return "BAD_FRAME"
        if (len(boot) != 8 or not 0 <= seq < 2**32 or not 0 <= ticks < 2**32
                or panel not in (0, 1) or tool not in (0, 1, 2) or run not in (0, 1, 2)):
            return "BAD_FRAME"
        if self.boot:
            if boot != self.boot:
                return "RESET"
            if now - self.host_ms > HEARTBEAT_LIMIT_MS:
                return "STALE"
            if seq == self.seq:
                return None  # Does not renew the heartbeat.
            if seq != (self.seq + 1) % 2**32:
                return "SEQUENCE_GAP"
            if (ticks - self.device_ms) % 2**32 > HEARTBEAT_LIMIT_MS:
                return "DEVICE_GAP"
        elif (tool, panel, run) != (0, 0, 0):
            return "NOT_READY"
        self.boot, self.seq, self.device_ms, self.host_ms = boot, seq, ticks, now
        if tool == 2 or run == 2:
            return "INVALID_CONTACT"
        if run and "panel" not in self.events and not panel:
            return "UNEXPECTED_RUN"
        if self.last[2] and not run:
            return "RUN_LOST"
        if tool and panel:
            self.events.setdefault("overlap", now)
        for index, (signal, name) in enumerate(((tool, "tool"), (panel, "panel"))):
            if signal and not self.last[index]:
                if name in self.events:
                    return "REPEATED_PRESS"
                self.events[name] = now
            if not signal and self.last[index]:
                self.events[name + "_released"] = now
        if run:
            self.events.setdefault("run", now)
        self.last = (tool, panel, run)
        if run and now - self.events["run"] >= RUN_STABLE_MS and not tool and not panel:
            if "tool" not in self.events:
                return "RUN_WITHOUT_CLICK"
            return "BENCH_OK" if "overlap" in self.events else "DISJOINT_CONTACTS"
        if self.events and now - min(self.events.values()) >= OBSERVATION_MS:
            if tool or panel:
                return "HELD"
            if "panel" not in self.events:
                return "CLICK_ONLY"
            return "RUN_UNSTABLE" if run else "NO_RUN"
        return None


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="dedicated BP1 bench board only")
    parser.add_argument("csv", type=Path, help="new capture file")
    args = parser.parse_args()
    trial = Trial()
    with args.csv.open("x", newline="") as output, serial.Serial(args.port, 115200, timeout=0.1) as port:
        writer = csv.writer(output)
        writer.writerow(["host_ms", "raw_BP1", "result"])
        port.reset_input_buffer()
        start = time.monotonic()
        partial = bytearray()
        while True:
            partial.extend(port.read_until(b"\n", size=96 - len(partial)))
            now = round((time.monotonic() - start) * 1000)
            complete = partial.endswith(b"\n")
            line = partial.decode("ascii", errors="replace").strip()
            if not complete and len(partial) >= 96:
                verdict = "BAD_FRAME"
            elif not trial.boot and (not complete or not line.startswith("BP1,")):
                if complete:
                    partial.clear()
                if now < 3000:
                    continue
                verdict = "NO_DEVICE"
            elif complete:
                partial.clear()
                before = trial.last
                first = not trial.boot
                verdict = trial.receive(line, now)
                if first and not verdict:
                    print("Ready for one manual press", flush=True)
                if trial.last != before:
                    print(now, "tool, panel, run =", trial.last, flush=True)
            elif now - trial.host_ms > HEARTBEAT_LIMIT_MS:
                verdict = "STALE"
            else:
                continue
            if not verdict and now > 60000:
                verdict = "SESSION_TIMEOUT"
            writer.writerow([now, line, verdict or ""])
            output.flush()
            if verdict:
                print(verdict, trial.events)
                return 0 if verdict == "BENCH_OK" else 1


if __name__ == "__main__":
    raise SystemExit(main())
