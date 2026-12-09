#!/usr/bin/env python3
"""Require a usable xUnit report from every ROS suite registered in CI.
检查每个已登记的 ROS 测试套件是否生成可用的 xUnit 报告。
"""

import argparse
from pathlib import Path
from xml.etree import ElementTree


# colcon writes pytest.xml for ament_python. ament_cmake_pytest writes the
# navigation report. iir_interfaces generates language bindings only.
# colcon 为 ament_python 生成 pytest.xml，导航报告由 ament_cmake_pytest
# 生成。iir_interfaces 只生成语言绑定。
REQUIRED_REPORTS = (
    'c50c_odom/pytest.xml',
    'c50c_uart3/pytest.xml',
    'iir_lidar_geometry/pytest.xml',
    'opi_robot/pytest.xml',
    'iir_vision_rknn/pytest.xml',
    'iir_interaction/pytest.xml',
    'iir_navigation/test_results/iir_navigation/test_costmap_sensors.xunit.xml',
)


def validate_report(path: Path) -> None:
    root = ElementTree.parse(path).getroot()
    if root.tag not in ('testsuites', 'testsuite'):
        raise ValueError('expected an xUnit testsuites or testsuite element')
    suites = root.findall('testsuite') if root.tag == 'testsuites' else [root]
    if not suites:
        raise ValueError('report contains no test suites')
    for suite in suites:
        cases = suite.findall('testcase')
        # Pytest can emit separate call and teardown entries for one test.
        # 同一个 pytest 用例的执行阶段与清理阶段可分别生成一条记录。
        if not 0 < int(suite.attrib['tests']) <= len(cases):
            raise ValueError('report has no tests or fewer cases than declared')
        if 'failures' not in suite.attrib:
            raise ValueError('missing failures attribute required by colcon test-result')
        for attribute, tag in (('failures', 'failure'), ('errors', 'error'), ('skipped', 'skipped')):
            found = sum(case.find(tag) is not None for case in cases)
            if int(suite.get(attribute, '0')) != found:
                raise ValueError(f'{attribute} count disagrees with testcase entries')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build_dir', type=Path, help='colcon build directory')
    args = parser.parse_args()
    failed = False
    for relative in REQUIRED_REPORTS:
        try:
            validate_report(args.build_dir / relative)
        except (OSError, ElementTree.ParseError, KeyError, ValueError) as exc:
            print(f'::error::{relative}: {exc}')
            failed = True
    if failed:
        return 1
    print(f'Found {len(REQUIRED_REPORTS)} usable ROS test reports')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
