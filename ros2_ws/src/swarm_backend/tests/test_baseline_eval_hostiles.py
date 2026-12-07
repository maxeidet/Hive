"""baseline_eval --hostiles 2 with surveillance2.yaml: two hostiles at once in the 3-defender
scene (the demo films' two-hostile shoots), one line per hostile."""
import shutil
from pathlib import Path

from swarm_backend.config import load_config
from swarm_backend.scenarios import baseline_eval, common

TWO = str(common.PKG / 'scenarios' / 'surveillance2.yaml')
FIXTURE = Path(__file__).resolve().parent / 'data' / 'baseline_eval_single'


def test_hostiles_2_rows(tmp_path):
    assert baseline_eval.main(['intercept', '--sim', '--quiet', '--config', TWO, '--hostiles', '2',
                               '--speeds', '4', '--seeds', '0', '--out', str(tmp_path)]) == 0
    rows = baseline_eval.load_runs(tmp_path / 'intercept.jsonl')
    assert [r['hostile_id'] for r in rows] == [4, 5]
    assert all(r['hostiles'] == 2 and r['seed'] == 0 for r in rows)
    assert len({r['base_defended'] for r in rows}) == 1


def test_old_rows_summarise_unchanged(tmp_path):
    shutil.copy(FIXTURE / 'intercept.jsonl', tmp_path / 'intercept.jsonl')
    config = load_config(common.PKG / common.SURVEILLANCE_CONFIG)
    assert baseline_eval.summary_text(tmp_path, config) == \
        (FIXTURE / 'expected_summary.txt').read_text()
