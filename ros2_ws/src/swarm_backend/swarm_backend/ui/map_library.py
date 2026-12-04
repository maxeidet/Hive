"""The saved 3D maps the operator UI lets the operator choose between (no ROS).

The working map is data/map.bt with its colours data/map_colors.npz: what the next mapping
mission starts from and adds to (explore/explore_node.py). Saved maps are folders in
data/maps/, each with the same two files. Choosing never deletes anything: before the working
map is replaced (by a blank map or a saved one) it is copied to data/maps/<date_time>/, unless
it is still the unchanged copy of a saved map.
"""
from __future__ import annotations

import filecmp
import re
import shutil
import time
from datetime import datetime
from pathlib import Path

MAP_FILE, COLORS_FILE = 'map.bt', 'map_colors.npz'
WORK_FILES = (MAP_FILE, COLORS_FILE)
SOURCE_FILE = 'map_source.txt'  # which saved map the working map was loaded from
SAVED_DIR = 'maps'
NAME = re.compile(r'[\w][\w .\-]{0,63}')
CHOICES = ('continue', 'blank', 'load')


def count_cubes(colors: Path) -> int | None:
    """The number of cubes in a colours file, None if it cannot be read."""
    import numpy as np
    try:
        with np.load(colors) as saved:
            return int(saved['keys'].shape[0])
    except (OSError, KeyError, ValueError):
        return None


class MapLibrary:
    def __init__(self, data: Path):
        self.data = Path(data)
        self.saved = self.data / SAVED_DIR
        self._cubes: dict[tuple[str, float], int | None] = {}

    # --- what there is -----------------------------------------------------

    def _describe(self, folder: Path, name: str | None) -> dict | None:
        files = [folder / f for f in WORK_FILES if (folder / f).is_file()]
        if not files:
            return None
        modified = max(f.stat().st_mtime for f in files)
        colors = folder / COLORS_FILE
        cubes = None
        if colors.is_file():
            key = (str(colors), colors.stat().st_mtime)
            if key not in self._cubes:
                self._cubes[key] = count_cubes(colors)
            cubes = self._cubes[key]
        return {'name': name, 'modified': datetime.fromtimestamp(modified).isoformat(timespec='seconds'),
                'cubes': cubes, 'size_kb': round(sum(f.stat().st_size for f in files) / 1e3),
                'has_map': (folder / MAP_FILE).is_file()}

    def working(self) -> dict | None:
        """The working map, None if there is none (the next mission starts blank)."""
        info = self._describe(self.data, None)
        if info is not None:
            info['source'] = self.source()
        return info

    def saved_maps(self) -> list[dict]:
        """The saved maps, newest first."""
        if not self.saved.is_dir():
            return []
        maps = [self._describe(d, d.name) for d in self.saved.iterdir()
                if d.is_dir() and NAME.fullmatch(d.name)]
        return sorted((m for m in maps if m), key=lambda m: m['modified'], reverse=True)

    def source(self) -> str | None:
        try:
            name = (self.data / SOURCE_FILE).read_text().strip()
        except OSError:
            return None
        return name if NAME.fullmatch(name) else None

    # --- changing it -------------------------------------------------------

    def _unchanged_copy(self) -> bool:
        """The working map is still exactly the saved map it was loaded from."""
        name = self.source()
        if name is None or not (self.saved / name).is_dir():
            return False
        for f in WORK_FILES:
            here, there = self.data / f, self.saved / name / f
            if here.is_file() != there.is_file():
                return False
            if here.is_file() and not filecmp.cmp(here, there, shallow=False):
                return False
        return True

    def archive(self) -> str | None:
        """Copy the working map into the saved maps. Its name, or None if there was nothing
        to keep (no working map, or an unchanged copy of a saved one)."""
        if not any((self.data / f).is_file() for f in WORK_FILES) or self._unchanged_copy():
            return None
        name = stamp = datetime.now().strftime('%Y-%m-%d_%H%M%S')
        n = 1
        while (self.saved / name).exists():
            n += 1
            name = f'{stamp}_{n}'
        (self.saved / name).mkdir(parents=True)
        for f in WORK_FILES:
            if (self.data / f).is_file():
                shutil.copy2(self.data / f, self.saved / name / f)
        return name

    def blank(self) -> str | None:
        """Keep the working map in the saved maps and start a blank one. The saved name."""
        kept = self.archive()
        for f in (*WORK_FILES, SOURCE_FILE):
            (self.data / f).unlink(missing_ok=True)
        return kept

    def load(self, name: str) -> str | None:
        """Keep the working map in the saved maps and make the saved map `name` the working
        one. The name the old working map was saved as. Raises ValueError on an unknown name."""
        if not isinstance(name, str) or not NAME.fullmatch(name) or not (self.saved / name).is_dir():
            raise ValueError(f'No saved map called {name!r}')
        if not any((self.saved / name / f).is_file() for f in WORK_FILES):
            raise ValueError(f'The saved map {name!r} has no map files')
        kept = self.archive()
        for f in WORK_FILES:
            src, dst = self.saved / name / f, self.data / f
            if src.is_file():
                tmp = dst.with_name(dst.name + '.loading')
                shutil.copy2(src, tmp)
                tmp.replace(dst)
            else:
                dst.unlink(missing_ok=True)
        (self.data / SOURCE_FILE).write_text(name + '\n')
        return kept

    def choose(self, data: dict) -> tuple[str, Path | None]:
        """Carry out the operator's choice, {'choice': 'continue' | 'blank' | 'load', 'name':
        saved map for 'load'}. (What happened, for the event log; the colours file the page
        should now show, or None for an empty map.) Raises ValueError on a bad choice."""
        choice = data.get('choice') if isinstance(data, dict) else None
        if choice not in CHOICES:
            raise ValueError(f'choice must be one of {", ".join(CHOICES)}')
        colors = self.data / COLORS_FILE
        if choice == 'continue':
            return 'Continuing the last map', colors if colors.is_file() else None
        if choice == 'blank':
            kept = self.blank()
            return 'Started a blank map' + (f' (the last one is saved as {kept})' if kept else ''), None
        name = data.get('name')
        kept = self.load(name)
        return (f'Loaded the saved map {name}' + (f' (the last one is saved as {kept})' if kept else ''),
                colors if colors.is_file() else None)


class CachedView:
    """What the page shows about the maps, read from disk at most every `ttl_s` (the page
    asks five times a second)."""

    def __init__(self, library: MapLibrary, ttl_s: float = 2.0):
        self.library, self.ttl_s = library, ttl_s
        self._at, self._view = -1e9, None

    def get(self) -> dict:
        now = time.monotonic()
        if self._view is None or now - self._at > self.ttl_s:
            self._view = {'working': self.library.working(), 'saved': self.library.saved_maps()}
            self._at = now
        return self._view

    def invalidate(self) -> None:
        self._view = None
