#!/usr/bin/env python3
"""Portable numerical checks. Not a ROS build or a Gazebo simulation."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
compiler = os.environ.get('CXX', 'clang++')
with tempfile.TemporaryDirectory(prefix='kibo-v112-tests-') as directory:
    for name in ('judge_geometry', 'route_planner', 'pose_route', 'control_regression', 'stabilization', 'predictive_braking', 'v13_integration', 'v14_regression'):
        executable = str(Path(directory) / name)
        subprocess.run([compiler, '-std=c++14', '-O2', '-I' + str(root / 'tests/standalone'),
                        str(root / 'tests' / (name + '_test.cpp')), '-o', executable], check=True)
        subprocess.run([executable], check=True)
        print(name + ': PASS', flush=True)

subprocess.run(['python3', str(root / 'tests/analysis_report_test.py')], check=True)

subprocess.run(['python3', str(root / 'tests/calibration_fit_test.py')], check=True)
