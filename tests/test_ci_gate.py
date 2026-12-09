"""Exercise the gate with the same dependency result shape as GitHub Actions."""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest
import yaml


WORKFLOW = Path(__file__).resolve().parents[1] / '.github/workflows/ci.yml'


@pytest.mark.parametrize('result,expected', [
    ('success', 0), ('skipped', 0), ('failure', 1), ('cancelled', 1),
])
def test_gate_checks_every_dependency(result, expected):
    workflow_jobs = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))['jobs']
    gate = workflow_jobs['ci-gate']
    assert set(gate['needs']) == workflow_jobs.keys() - {'ci-gate'}
    step = next(step for step in gate['steps'] if step['name'] == 'Aggregate required job results')
    assert gate['if'] == 'always()'
    assert step['env'] == {'REQUIRED_JOBS': '${{ toJSON(needs) }}'}

    jobs = {job: {'result': 'success', 'outputs': {}} for job in gate['needs']}
    jobs['branch-policy']['result'] = 'skipped'
    jobs['additional-job'] = {'result': result, 'outputs': {'text': 'not printed'}}
    script = step['run'].splitlines()
    assert script[0] == "python3 - <<'PY'" and script[-1] == 'PY'
    actual = subprocess.run(
        [sys.executable, '-'], input='\n'.join(script[1:-1]), capture_output=True, text=True,
        env=os.environ | {'REQUIRED_JOBS': json.dumps(jobs)}, check=False,
    )
    assert actual.returncode == expected, actual.stderr
    assert 'Job [branch-policy]: skipped (ok)' in actual.stdout
    assert '[additional-job]' in actual.stdout
    assert 'not printed' not in actual.stdout
    assert f"ci-gate: {'FAILED' if expected else 'PASSED'}" in actual.stdout
