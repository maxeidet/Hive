"""Choosing which 3D map to work on (ui/map_library.py), no ROS."""
import numpy as np
import pytest

from swarm_backend.ui.map_library import CachedView, MapLibrary


def colours(path, n):
    np.savez_compressed(path, resolution=0.25, keys=np.zeros((n, 3), np.int16),
                        rgb=np.zeros((n, 3), np.uint8), seen=np.zeros(n, bool))


def working(data, n=3, tag=b'map'):
    (data / 'map.bt').write_bytes(tag)
    colours(data / 'map_colors.npz', n)


def test_nothing_yet(tmp_path):
    lib = MapLibrary(tmp_path)
    assert lib.working() is None and lib.saved_maps() == []
    assert lib.archive() is None  # nothing to keep
    assert lib.choose({'choice': 'continue'}) == ('Continuing the last map', None)


def test_blank_keeps_the_last_map_in_the_saved_maps(tmp_path):
    working(tmp_path, n=5)
    lib = MapLibrary(tmp_path)
    assert lib.working()['cubes'] == 5
    text, show = lib.choose({'choice': 'blank'})
    assert show is None and 'saved as' in text
    assert lib.working() is None
    [saved] = lib.saved_maps()
    assert saved['cubes'] == 5 and saved['has_map']
    assert (tmp_path / 'maps' / saved['name'] / 'map.bt').read_bytes() == b'map'


def test_load_swaps_in_a_saved_map_and_keeps_the_working_one(tmp_path):
    working(tmp_path, n=5, tag=b'today')
    (tmp_path / 'maps' / 'dec3').mkdir(parents=True)
    (tmp_path / 'maps' / 'dec3' / 'map.bt').write_bytes(b'dec3')
    colours(tmp_path / 'maps' / 'dec3' / 'map_colors.npz', 9)
    lib = MapLibrary(tmp_path)
    text, show = lib.choose({'choice': 'load', 'name': 'dec3'})
    assert show == tmp_path / 'map_colors.npz' and 'dec3' in text
    assert (tmp_path / 'map.bt').read_bytes() == b'dec3'
    assert lib.working()['source'] == 'dec3' and lib.working()['cubes'] == 9
    names = [m['name'] for m in lib.saved_maps()]
    assert 'dec3' in names and len(names) == 2  # today's map was kept
    # Leaving an unchanged copy of a saved map does not save it again...
    lib.choose({'choice': 'blank'})
    assert len(lib.saved_maps()) == 2
    # ...but one that a mission has added to is kept.
    lib.choose({'choice': 'load', 'name': 'dec3'})
    (tmp_path / 'map.bt').write_bytes(b'dec3 and more')
    lib.choose({'choice': 'blank'})
    assert len(lib.saved_maps()) == 3


@pytest.mark.parametrize('bad', [{}, {'choice': 'delete'}, {'choice': 'load'},
                                 {'choice': 'load', 'name': '../data'},
                                 {'choice': 'load', 'name': 'missing'}])
def test_bad_choices_are_refused_and_change_nothing(tmp_path, bad):
    working(tmp_path)
    lib = MapLibrary(tmp_path)
    with pytest.raises(ValueError):
        lib.choose(bad)
    assert (tmp_path / 'map.bt').read_bytes() == b'map'
    assert lib.saved_maps() == []


def test_the_view_is_read_again_after_a_change(tmp_path):
    lib = MapLibrary(tmp_path)
    view = CachedView(lib, ttl_s=60.0)
    assert view.get()['working'] is None
    working(tmp_path)
    assert view.get()['working'] is None  # cached
    view.invalidate()
    assert view.get()['working']['cubes'] == 3


def test_the_preview_asks_for_a_map_before_the_first_area(tmp_path):
    from swarm_backend.ui.preview import PreviewUi
    ui = PreviewUi(drones=0, cubes=10, data_dir=tmp_path)
    assert ui.state()['maps']['chosen'] is False
    area = {'circle': {'centre': [10.0, 0.0], 'radius_m': 5.0}}
    with pytest.raises(ValueError):
        ui.set_map_area(area)
    ui.set_map_area({'points': []})  # a Clear is fine
    ui.choose_map({'choice': 'blank'})
    assert ui.state()['maps']['chosen'] is True
    assert ui.set_map_area(area).shape == 'circle'
