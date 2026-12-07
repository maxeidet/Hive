"""Every PX4 we start stamps with its own clock (UXRCE_DDS_SYNCT=0); see STAMP_JUMP_S in
swarm_backend/px4/px4_drone.py for why. Host only: `python3 -m pytest docker/test_px4_clock.py`."""
import re
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
STARTS = ['docker/start-stellar.sh', 'docker/start-dev.sh', 'docker/start-dev-linux.sh',
          'ros2_ws/src/swarm_backend/mount-backend.sh',
          'ros2_ws/src/swarm_backend/swarm_backend/scenarios/gazebo_surveillance.py']


def test_every_px4_start_turns_off_the_wall_clock_sync():
    for rel in STARTS:
        text = (REPO / rel).read_text()
        starts = len(re.findall(r"px4-gazebo'?,? '?-i", text))
        syncs = text.count('PX4_PARAM_UXRCE_DDS_SYNCT')
        assert starts >= 1, f'{rel}: no PX4 start found (moved?)'
        assert syncs >= starts, f'{rel}: {starts} PX4 starts, {syncs} with UXRCE_DDS_SYNCT=0'


def test_no_other_file_starts_px4():
    found = {str(p.relative_to(REPO)) for p in REPO.rglob('*')
             if p.suffix in ('.sh', '.py') and p.is_file() and 'test' not in p.name
             and re.search(r"px4-gazebo'?,? '?-i", p.read_text(errors='ignore'))}
    assert found <= set(STARTS), f'PX4 also started in {sorted(found - set(STARTS))}'
