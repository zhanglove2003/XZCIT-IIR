"""Exercise the gate with the same dependency result shape as GitHub Actions."""

import json
import os
from pathlib import Path
import shlex
import subprocess
import sys

import pytest
import yaml


WORKFLOW = Path(__file__).resolve().parents[1] / '.github/workflows/ci.yml'

CONDITIONAL_FLAGS = {
    'firmware-build': 'firmware',
    'firmware-host-test': 'firmware',
    'ros2-build-and-test': 'ros2',
    'gateway-and-deploy-test': 'gateway_deploy',
    'web-next-test': 'web_next',
    'caddy-validate': 'caddy',
    'android-build-and-test': 'android',
}


def gate_step():
    workflow_jobs = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))['jobs']
    gate = workflow_jobs['ci-gate']
    assert set(gate['needs']) == workflow_jobs.keys() - {'ci-gate'}
    step = next(step for step in gate['steps'] if step['name'] == 'Aggregate required job results')
    assert gate['if'] == 'always()'
    assert step['env'] == {'REQUIRED_JOBS': '${{ toJSON(needs) }}'}
    assert 'if' not in workflow_jobs['changes']
    assert 'if' not in workflow_jobs['encoding-check']
    assert workflow_jobs['branch-policy']['if'] == "github.event_name == 'pull_request'"
    for job, flag in CONDITIONAL_FLAGS.items():
        assert workflow_jobs[job]['needs'] == ['changes']
        assert workflow_jobs[job]['if'] == f"needs.changes.outputs.{flag} == 'true'"
    return gate['needs'], step['run']


def run_gate(source, jobs, event):
    script = source.splitlines()
    assert script[0] == "python3 - <<'PY'" and script[-1] == 'PY'
    return subprocess.run(
        [sys.executable, '-'], input='\n'.join(script[1:-1]), capture_output=True, text=True,
        env=os.environ | {'REQUIRED_JOBS': json.dumps(jobs), 'GITHUB_EVENT_NAME': event},
        check=False,
    )


def default_jobs(event, flag_overrides=None):
    needs, _ = gate_step()
    flags = {flag: 'true' for flag in set(CONDITIONAL_FLAGS.values())}
    if flag_overrides:
        flags.update(flag_overrides)
    jobs = {name: {'result': 'success', 'outputs': {}} for name in needs}
    jobs['changes']['outputs'] = flags
    if event != 'pull_request':
        jobs['branch-policy']['result'] = 'skipped'
    return jobs


@pytest.mark.parametrize('event,job,result,expected', [
    ('pull_request', 'branch-policy', 'success', 0),
    ('push', 'branch-policy', 'skipped', 0),
    ('workflow_dispatch', 'branch-policy', 'skipped', 0),
    ('pull_request', 'branch-policy', 'skipped', 1),
    ('push', 'branch-policy', 'failure', 1),
    ('push', 'web-next-test', 'skipped', 1),
    ('pull_request', 'firmware-build', 'skipped', 1),
    ('push', 'web-next-test', 'failure', 1),
    ('push', 'web-next-test', 'cancelled', 1),
    ('push', 'web-next-test', 'unknown', 1),
    ('pull_request', 'changes', 'failure', 1),
    ('pull_request', 'encoding-check', 'skipped', 1),
])
def test_gate_checks_required_results_for_the_event(event, job, result, expected):
    _, source = gate_step()
    jobs = default_jobs(event)
    outputs = dict(jobs[job]['outputs'])
    outputs['text'] = 'not printed'
    jobs[job] = {'result': result, 'outputs': outputs}
    actual = run_gate(source, jobs, event)
    assert actual.returncode == expected, actual.stderr
    assert all(f'[{name}]' in actual.stdout for name in jobs)
    assert 'not printed' not in actual.stdout
    assert f"ci-gate: {'FAILED' if expected else 'PASSED'}" in actual.stdout


def test_gate_allows_path_filtered_skips_when_changes_flag_is_false():
    _, source = gate_step()
    jobs = default_jobs('pull_request', {flag: 'false' for flag in set(CONDITIONAL_FLAGS.values())})
    for job in CONDITIONAL_FLAGS:
        jobs[job]['result'] = 'skipped'
    actual = run_gate(source, jobs, 'pull_request')
    assert actual.returncode == 0, actual.stderr
    assert 'ci-gate: PASSED' in actual.stdout


def test_gate_rejects_filtered_skip_when_changes_job_failed():
    _, source = gate_step()
    jobs = default_jobs('pull_request', {'web_next': 'false'})
    jobs['changes']['result'] = 'failure'
    jobs['web-next-test']['result'] = 'skipped'
    actual = run_gate(source, jobs, 'pull_request')
    assert actual.returncode == 1
    assert 'ci-gate: FAILED' in actual.stdout


def test_gate_fails_when_no_job_results_are_available():
    _, source = gate_step()
    actual = run_gate(source, {}, 'pull_request')
    assert actual.returncode == 1
    assert 'no required job results' in actual.stderr


def test_repository_checks_discover_repository_tests_in_a_single_job():
    jobs = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))['jobs']
    repository_steps = {step.get('name'): step for step in jobs['encoding-check']['steps']}
    run = shlex.split(repository_steps['Run repository tests']['run'])
    assert run[:4] == ['python', '-m', 'pytest', 'tests']
    assert '--ignore=tests/firmware_unit' in run
    for step in jobs['gateway-and-deploy-test']['steps']:
        assert 'tests/test_ci_gate.py' not in step.get('run', '')


def test_deployment_job_discovers_offline_tests_and_keeps_caddy_in_its_own_job():
    jobs = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))['jobs']
    steps = jobs['gateway-and-deploy-test']['steps']
    run = next(step['run'] for step in steps if step.get('name') == 'Run Python service and deployment tests')
    args = shlex.split(run.replace('\\\n', ' '))
    assert args[:5] == ['python', '-X', 'utf8', '-m', 'pytest']
    assert set(args[5:]) == {
        'Master/Gateway/tests', 'Master/OTA/tests', 'Master/BLE/tests', 'deploy/test',
        '--ignore=deploy/test/test_caddy_dual.py', '-q',
    }
    caddy = next(step['run'] for step in jobs['caddy-validate']['steps']
                 if step.get('name') == 'Test HTTP and HTTPS routing')
    assert 'CADDY_BIN=' in caddy
    assert 'python3 deploy/test/test_caddy_dual.py' in caddy


@pytest.mark.parametrize('workflow_name,job,steps', [
    ('ci.yml', 'web-next-test', {
        'Rust format and lint': 'clippy',
        'Rust tests': 'test',
        'Cross-compile Web-Next (aarch64 musl)': 'build',
    }),
    ('release.yml', 'build-release', {'Build Web-Next (aarch64 musl)': 'build'}),
])
def test_web_next_ci_and_release_use_the_committed_cargo_lock(workflow_name, job, steps):
    workflow = yaml.safe_load(WORKFLOW.with_name(workflow_name).read_text(encoding='utf-8'))
    job_steps = {step.get('name'): step for step in workflow['jobs'][job]['steps']}
    for name, verb in steps.items():
        commands = job_steps[name]['run'].replace('\\\n', ' ').splitlines()
        cargo = [shlex.split(line, comments=True) for line in commands
                 if line.strip().startswith(f'cargo {verb} ')]
        assert len(cargo) == 1, name
        args = cargo[0][2:]
        cargo_args = args[:args.index('--')] if '--' in args else args
        assert '--locked' in cargo_args, name
