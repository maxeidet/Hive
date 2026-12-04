"""What the operator UI's web server hands out."""
import http.client
import threading
from http.server import ThreadingHTTPServer

import pytest

from swarm_backend.explore.cube_colors import decode
from swarm_backend.nodes.operator_ui import STATIC_DIR, make_handler
from swarm_backend.ui.cubes import CubeStore
from swarm_backend.ui.model import background
from test_ui_cubes import msg


class Ui:
    def __init__(self, show_photo=False):
        self.show_photo, self.cubes = show_photo, CubeStore()

    def state(self, events_after=0):
        return {}


@pytest.fixture
def serve():
    servers = []

    def start(ui):
        server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(ui))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        servers.append(server)

        def get(path):
            c = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
            c.request('GET', path)
            r = c.getresponse()
            return r.status, r.getheader('Content-Type'), r.read()
        return get
    yield start
    for s in servers:
        s.shutdown()
        s.server_close()


def test_cubes(serve):
    ui = Ui()
    ui.cubes.apply(msg(True, [[1, 2, 3]]))
    get = serve(ui)
    status, kind, body = get('/api/cubes?after=0')
    d = decode(body)
    assert (status, kind) == (200, 'application/octet-stream') and d.changed.tolist() == [[1, 2, 3]]
    assert len(decode(get(f'/api/cubes?after={d.version}')[2]).changed) == 0
    for bad in ('/api/cubes', '/api/cubes?after=x', '/api/cubes?after=-4'):
        assert decode(get(bad)[2]).reset


def test_scripts_are_served_from_here(serve):
    get = serve(Ui())
    names = sorted(p.name for p in (STATIC_DIR / 'vendor').glob('*.js'))
    assert names == ['OrbitControls.js', 'three.module.min.js']
    for path in ['/cubes3d.js'] + [f'/vendor/{n}' for n in names]:
        assert get(path)[:2] == (200, 'text/javascript'), path


@pytest.mark.parametrize('path', [
    '/vendor/../operator_ui.py', '/vendor/%2e%2e/index.html', '/vendor/none.js', '/vendor/',
    '/vendor/../../../nodes/operator_ui.py', '/../setup.py', '/vendor/README.md'])
def test_nothing_else_is_served(serve, path):
    assert serve(Ui())(path)[0] == 404


def test_nothing_is_loaded_from_the_internet():
    for path in [STATIC_DIR / 'index.html', STATIC_DIR / 'cubes3d.js',
                 *(STATIC_DIR / 'vendor').glob('*.js')]:
        text = path.read_text()
        for word in ('from "http', "from 'http", 'src="http', 'href="http', 'import("http',
                     "import('http", '"three": "http'):
            assert word not in text, (path.name, word)


def test_the_photo_is_hidden_unless_asked_for(serve, tmp_path):
    assert serve(Ui())('/map.png')[0] == 404
    if (STATIC_DIR / 'map.png').is_file():
        assert serve(Ui(show_photo=True))('/map.png')[0] == 200
        assert background(STATIC_DIR, True) is not None
    assert background(STATIC_DIR, False) is None
