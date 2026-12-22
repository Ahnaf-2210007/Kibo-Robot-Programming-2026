#!/usr/bin/env python3
"""Summarize a V10/V11 log or result ZIP without modifying calibration settings."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import re
import statistics
import zipfile


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def analyze(texts, authoritative=None):
    telemetry, audits, latencies = [], [], []
    attempts = Counter()
    margin_breaches = 0
    awards = {}
    for text in texts:
        for line in text.splitlines():
            match = re.search(r'(?:V(?:10|11(?:_[12])?)|V1[234567])_TELEMETRY\s+(\{.*\})', line)
            if match:
                try:
                    row = json.loads(match.group(1))
                    if finite(row.get('simulation_time')):
                        telemetry.append(row)
                except (ValueError, TypeError):
                    pass
            match = re.search(r'(?:V11(?:_[12])?|V1[234567])_CALIBRATION\s+(\{.*\})', line)
            if match:
                try:
                    audits.append(json.loads(match.group(1)))
                except ValueError:
                    pass
            match = re.search(r'(?:V11(?:_[12])?|V1[234567])_JUDGE_TIMING checkpoint=(\d+) latency=([0-9.]+)', line)
            if match:
                latencies.append(float(match.group(2)))
            match = re.search(r'(?:CP|Goal) (\d+) attempt (\d+)', line)
            if match:
                attempts[match.group(1)] = max(attempts[match.group(1)], int(match.group(2)))
            match = re.search(r'(?:V(?:10|11(?:_[12])?)|V1[234567])_AWARD checkpoint=(\d+) band=(\d+) margin_breached=(\d+)', line)
            if match:
                awards[match.group(1)] = {'band': int(match.group(2)), 'margin_breached': bool(int(match.group(3)))}
    # Deduplicate mirrored ROS logs by time and checkpoint.
    rows = {(r['simulation_time'], r.get('checkpoint_id')): r for r in telemetry}
    rows = sorted(rows.values(), key=lambda r: r['simulation_time'])
    phases, saturation = Counter(), 0.0
    activities=Counter()
    per_checkpoint={}
    for a, b in zip(rows, rows[1:]):
        dt = b['simulation_time'] - a['simulation_time']
        if not 0 < dt <= 1.0:
            continue
        phases[a.get('control_mode', 'unknown')] += dt
        for key in ('capture_active','braking_required','physical_deceleration'):
            if a.get(key):
                activities[key]+=dt
                cp=str(a.get('checkpoint_id', -1))
                per_checkpoint.setdefault(cp,Counter())[key]+=dt
        if a.get('transit_phase')=='planned_brake':activities['planned_braking']+=dt
        if a.get('linear_power',0)<0:activities['commanded_energy_removal']+=dt
        if a.get('force_budget', 0) + a.get('torque_budget', 0) >= .98:
            saturation += dt
    speeds = [math.sqrt(sum(x*x for x in r['estimated_velocity_world'])) for r in rows
              if isinstance(r.get('estimated_velocity_world'), list) and len(r['estimated_velocity_world']) == 3
              and all(finite(x) for x in r['estimated_velocity_world'])]
    uncertainty = [r['velocity_uncertainty'] for r in rows if finite(r.get('velocity_uncertainty'))]
    signed = [max(0.0, -r['signed_along_path_error']) for r in rows if finite(r.get('signed_along_path_error'))]
    braking_rows = [r for r in rows if r.get('braking_required', r.get('required_braking', 0) > 0)]
    violations = sum(not r.get('braking_verified', r.get('braking_satisfied', True)) for r in braking_rows)
    infeasible = sum(r.get('braking_feasible') is False or r.get('braking_feasible') == 0 for r in braking_rows)
    shortfalls = [max(0.0, r['braking_reserved_force'] - r['braking_delivered_force']) for r in braking_rows
                  if finite(r.get('braking_reserved_force')) and finite(r.get('braking_delivered_force'))]
    margin_breaches = sum(a['margin_breached'] for a in awards.values())
    accelerating=[r for r in rows if r.get('transit_phase')=='accelerate' and not r.get('braking_required')]
    accel_forces=[math.sqrt(sum(x*x for x in r['commanded_force_body'])) for r in accelerating if 'commanded_force_body' in r]
    accel_refs=[math.sqrt(sum(x*x for x in r['reference_acceleration'])) for r in accelerating if 'reference_acceleration' in r]
    return {
        'telemetry_samples': len(rows),
        'transit_phase_samples': dict(Counter(r.get('transit_phase','unknown') for r in rows)),
        'peak_published_force_N': max((math.sqrt(sum(x*x for x in r['commanded_force_body'])) for r in rows if 'commanded_force_body' in r),default=None),
        'median_accelerating_force_N': statistics.median(accel_forces) if accel_forces else None,
        'median_accelerating_reference_mps2': statistics.median(accel_refs) if accel_refs else None,
        'observed_telemetry_span_seconds': rows[-1]['simulation_time'] - rows[0]['simulation_time'] if rows else None,
        'phase_seconds_sampled': dict(phases),
        'overlapping_activity_seconds_sampled': dict(activities),
        'checkpoint_activity_seconds_sampled': {k:dict(v) for k,v in per_checkpoint.items()},
        'saturation_seconds_sampled': saturation,
        'maximum_estimated_speed': max(speeds, default=None),
        'median_velocity_uncertainty': statistics.median(uncertainty) if uncertainty else None,
        'maximum_signed_overshoot': max(signed, default=None),
        'braking_reservation_failure_samples': violations,
        'mandatory_braking_samples': len(braking_rows),
        'physically_uncertified_braking_samples': infeasible,
        'maximum_command_braking_shortfall': max(shortfalls, default=None),
        'mandatory_braking_positive_power_samples': sum(r.get('linear_power', 0) > 1e-8 for r in braking_rows),
        'awards': awards,
        'level3_awards': sum(a['band'] == 3 for a in awards.values()),
        'internal_margin_breaches_at_award': margin_breaches,
        'attempts_by_checkpoint': dict(attempts),
        'attempts_beyond_first': sum(max(0, n-1) for n in attempts.values()),
        'judgement_latency_mean': statistics.mean(latencies) if latencies else None,
        'latest_calibration_diagnostics': max(audits, key=lambda r: r.get('simulation_time', 0)) if audits else None,
        'authoritative_results': authoritative or {},
        'limitations': [
            'Telemetry span is not authoritative mission duration.',
            'Sampled phase and saturation durations omit gaps over one second.',
            'Calibration diagnostics do not certify profiles or modify calibration.yaml.',
            'Compare matched seeds/courses; preserve authoritative result JSON.'
        ]
    }


def read_source(path):
    if zipfile.is_zipfile(path):
        texts, results = [], {}
        with zipfile.ZipFile(path) as archive:
            for item in archive.infolist():
                if item.is_dir() or item.file_size > 100_000_000:
                    continue
                name = item.filename.lower()
                if name.endswith(('.log', '.txt')):
                    texts.append(archive.read(item).decode('utf-8', errors='replace'))
                elif name.endswith('result.json'):
                    results[item.filename] = json.loads(archive.read(item))
        return texts, results
    return [Path(path).read_text(errors='replace')], {}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    texts, results = read_source(args.input)
    report = analyze(texts, results)
    output = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n'
    if args.output:
        args.output.write_text(output)
    else:
        print(output, end='')


if __name__ == '__main__':
    main()
