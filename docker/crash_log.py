#!/usr/bin/env python3
"""Log memory, load and the GPU to disk every 2 s, to see afterwards why the computer froze.

start-stellar.sh runs it while the simulation runs. Each line is synced to disk at once, so
what was written survives a hard reset. Logs: runs/crashlog/<date-time>.jsonl, one JSON
object a line, the newest KEEP files; about 1-2 MB per hour. Linux only, standard library only.

    python3 docker/crash_log.py [--dir DIR] [--interval S] [--parent PID]

A line holds:
  mem_available_mb, swap_used_mb, mem_pressure  low memory and time lost waiting for it
  load, gap_s                                  gap_s far above the interval: the computer stalled
  top                                          your processes with the most RAM: [name, pid, MB]
  gpu, gpu_age_s                               the last nvidia-smi answer and how old it is. nvidia-smi
                                               runs in its own thread, so a hung driver shows up as a
                                               growing gpu_age_s while the memory lines continue
Other users' processes are not logged.
"""
import argparse
import json
import os
import subprocess
import threading
import time
from pathlib import Path

KEEP = 20
TOP = 10
GPU_QUERY = 'memory.used,memory.total,utilization.gpu,temperature.gpu,power.draw,pstate'


def meminfo() -> dict:
    out = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        key, _, value = line.partition(':')
        out[key] = int(value.split()[0]) // 1024
    return out


def pressure() -> str:
    try:
        return ' | '.join(Path('/proc/pressure/memory').read_text().splitlines())
    except OSError:
        return ''


def top_processes() -> list:
    page_mb = os.sysconf('SC_PAGE_SIZE') / 2**20
    uid, found = os.getuid(), []
    for d in Path('/proc').iterdir():
        if not d.name.isdigit():
            continue
        try:
            if d.stat().st_uid != uid:
                continue
            rss = int((d / 'statm').read_text().split()[1]) * page_mb
            found.append([(d / 'comm').read_text().strip(), int(d.name), round(rss)])
        except (OSError, IndexError, ValueError):  # the process ended meanwhile
            continue
    return sorted(found, key=lambda p: -p[2])[:TOP]


class Gpu(threading.Thread):
    def __init__(self, interval: float):
        super().__init__(daemon=True)
        self.interval, self.value, self.at = interval, None, time.monotonic()

    def run(self):
        while True:
            try:
                r = subprocess.run(['nvidia-smi', f'--query-gpu={GPU_QUERY}',
                                    '--format=csv,noheader,nounits'],
                                   capture_output=True, text=True, timeout=10)
                self.value = (r.stdout or r.stderr).strip()[:300]
                if r.returncode == 0:
                    self.at = time.monotonic()
            except FileNotFoundError:
                self.value = 'no nvidia-smi'
                return
            except Exception as e:
                self.value = f'failed: {type(e).__name__}'
            time.sleep(self.interval)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--dir', type=Path,
                        default=Path(__file__).resolve().parent.parent / 'runs' / 'crashlog')
    parser.add_argument('--interval', type=float, default=2.0)
    parser.add_argument('--parent', type=int, help='stop when this process has ended')
    args = parser.parse_args()

    args.dir.mkdir(parents=True, exist_ok=True)
    for old in sorted(args.dir.glob('*.jsonl'))[:-(KEEP - 1)]:
        old.unlink(missing_ok=True)
    path = args.dir / time.strftime('%Y%m%d-%H%M%S.jsonl')
    gpu = Gpu(args.interval)
    gpu.start()
    last = time.monotonic()
    with open(path, 'a') as f:
        dir_fd = os.open(args.dir, os.O_RDONLY)  # the new file name must survive too
        os.fsync(dir_fd)
        os.close(dir_fd)
        while args.parent is None or os.path.exists(f'/proc/{args.parent}'):
            m, now = meminfo(), time.monotonic()
            f.write(json.dumps({
                'time': time.strftime('%Y-%m-%d %H:%M:%S'),
                'gap_s': round(now - last, 1),
                'mem_available_mb': m['MemAvailable'],
                'swap_used_mb': m['SwapTotal'] - m['SwapFree'],
                'mem_pressure': pressure(),
                'load': os.getloadavg(),
                'gpu': gpu.value,
                'gpu_age_s': round(now - gpu.at, 1),
                'top': top_processes(),
            }) + '\n')
            f.flush()
            os.fsync(f.fileno())
            last = now
            time.sleep(args.interval)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        pass
