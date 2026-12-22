#!/usr/bin/env python3
import importlib.util
from pathlib import Path
spec = importlib.util.spec_from_file_location('analyze_run', Path(__file__).resolve().parents[1] / 'scripts/analyze_run.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
text = '''V11_2_TELEMETRY {"simulation_time":1,"checkpoint_id":1,"control_mode":"BRAKE","force_budget":0.8,"torque_budget":0.2,"signed_along_path_error":0.1,"braking_required":1,"braking_verified":1,"braking_feasible":1,"braking_reserved_force":0.05,"braking_delivered_force":0.05}
V11_2_TELEMETRY {"simulation_time":1.25,"checkpoint_id":1,"control_mode":"HOLD","signed_along_path_error":-0.02,"braking_required":1,"braking_verified":0,"braking_feasible":0,"braking_reserved_force":0.05,"braking_delivered_force":0.04}
V11_2_AWARD checkpoint=1 band=3 margin_breached=1
CP 1 attempt 2
V11_2_JUDGE_TIMING checkpoint=1 latency=0.8 expected=0.9
V11_2_CALIBRATION {"simulation_time":1.25,"diagnostic_only":true}
'''
report = module.analyze([text, text], {'result.json': {'goal': True}})
assert report['telemetry_samples'] == 2
assert report['level3_awards'] == 1
assert report['internal_margin_breaches_at_award'] == 1
assert report['attempts_beyond_first'] == 1
assert report['braking_reservation_failure_samples'] == 1
assert report['maximum_signed_overshoot'] == .02
assert report['saturation_seconds_sampled'] == .25
assert report['authoritative_results']['result.json']['goal']
assert report['mandatory_braking_samples'] == 2
assert report['physically_uncertified_braking_samples'] == 1
assert abs(report['maximum_command_braking_shortfall'] - .01) < 1e-9
# Earlier logs remain readable with their original field names.
legacy = text.replace('V11_2', 'V11_1').replace('"braking_required":1', '"required_braking":0.02').replace('"braking_verified":0', '"braking_satisfied":false')
assert module.analyze([legacy])['braking_reservation_failure_samples'] == 1
print('Analysis report test: PASS')
