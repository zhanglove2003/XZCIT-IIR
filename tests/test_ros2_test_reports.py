"""Exercise the ROS CI report preflight through its command-line entry point.
通过命令行入口验证 ROS CI 的测试报告前置检查。
"""

import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / '.github/scripts/require_ros2_test_reports.py'
PYTHON_REPORTS = (
    'c50c_odom/pytest.xml',
    'c50c_uart3/pytest.xml',
    'iir_lidar_geometry/pytest.xml',
    'opi_robot/pytest.xml',
    'iir_vision_rknn/pytest.xml',
    'iir_interaction/pytest.xml',
)
NAVIGATION_REPORT = 'iir_navigation/test_results/iir_navigation/test_costmap_sensors.xunit.xml'
PASS = (
    '<testsuite tests="1" failures="0" errors="0" skipped="0">'
    '<testcase classname="test_sensor" name="test_update"/>'
    '</testsuite>'
)


@pytest.fixture
def build_dir(tmp_path):
    for relative in (*PYTHON_REPORTS, NAVIGATION_REPORT):
        path = tmp_path / relative
        path.parent.mkdir(parents=True)
        path.write_text(f'<testsuites>{PASS}</testsuites>', encoding='utf-8')
    return tmp_path


def run_preflight(build_dir):
    return subprocess.run(
        [sys.executable, str(SCRIPT), str(build_dir)],
        check=False, capture_output=True, text=True, encoding='utf-8',
    )


def test_all_registered_suites_have_reports(build_dir):
    (build_dir / NAVIGATION_REPORT).write_text(PASS, encoding='utf-8')
    assert run_preflight(build_dir).returncode == 0


def test_accepts_skips_and_leaves_reported_failure_to_colcon(build_dir):
    skip = PASS.replace('skipped="0"', 'skipped="1"').replace('/>', '><skipped/></testcase>')
    failure = PASS.replace('failures="0"', 'failures="1"').replace('/>', '><failure/></testcase>')
    (build_dir / NAVIGATION_REPORT).write_text(skip, encoding='utf-8')
    (build_dir / PYTHON_REPORTS[0]).write_text(failure, encoding='utf-8')
    assert run_preflight(build_dir).returncode == 0


def test_one_test_can_have_separate_call_and_teardown_entries(build_dir):
    (build_dir / NAVIGATION_REPORT).write_text(
        '<testsuite tests="1" failures="1" errors="1">'
        '<testcase classname="sensor" name="test_update"><failure/></testcase>'
        '<testcase classname="sensor" name="test_update"><error/></testcase>'
        '</testsuite>',
        encoding='utf-8',
    )
    assert run_preflight(build_dir).returncode == 0


@pytest.mark.parametrize('report', [PYTHON_REPORTS[0], NAVIGATION_REPORT])
def test_one_missing_suite_fails_even_with_other_reports(build_dir, report):
    (build_dir / report).unlink()
    result = run_preflight(build_dir)
    assert result.returncode == 1
    assert report in result.stdout


@pytest.mark.parametrize('contents', [
    '<testsuite',
    '<Site/>',
    '<testsuites/>',
    '<testsuite tests="0" failures="0"/>',
    '<testsuite tests="1" failures="0"/>',
    PASS.replace('failures="0"', 'failures="1"'),
    PASS.replace('/>', '><error/></testcase>'),
    PASS.replace('failures="0"', 'failures="invalid"'),
])
def test_invalid_or_empty_report_fails(build_dir, contents):
    (build_dir / NAVIGATION_REPORT).write_text(contents, encoding='utf-8')
    result = run_preflight(build_dir)
    assert result.returncode == 1
    assert NAVIGATION_REPORT in result.stdout
