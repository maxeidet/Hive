"""Memory of the planner and map processes, to data/memory.csv while an exploration runs."""
import time
from pathlib import Path

NAMES = ('/lib/daep/', 'octomap_server_node')


def processes(proc: Path = Path('/proc')) -> dict[str, int]:
    """Name -> memory (RSS) in MB of every process whose command is one of NAMES."""
    out: dict[str, int] = {}
    for d in proc.iterdir():
        if not d.name.isdigit():
            continue
        try:
            words = (d / 'cmdline').read_bytes().decode(errors='replace').split('\0')
            status = (d / 'status').read_text()
        except OSError:  # it just ended
            continue
        # A script's path comes after its interpreter's.
        exe = next((w for w in words[:2] if any(n in w for n in NAMES)), None)
        rss = next((l.split()[1] for l in status.splitlines() if l.startswith('VmRSS')), None)
        if exe and rss:
            out[exe.rsplit('/', 1)[-1]] = int(rss) // 1024
    return out


def log_memory(path: Path, running, period_s: float = 2.0) -> None:
    """Append `time, process, MB` lines while running() is true."""
    start = time.monotonic()
    with open(path, 'w') as f:
        f.write('Time, Process, MB\n')
        while running():
            for name, mb in sorted(processes().items()):
                f.write(f'{time.monotonic() - start:.0f}, {name}, {mb}\n')
            f.flush()
            time.sleep(period_s)
