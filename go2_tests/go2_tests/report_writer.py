"""Writes quantitative benchmark results to benchmark_report.json and benchmark_report.md."""
from __future__ import annotations

from datetime import datetime, timezone
import json
import os
from typing import Any, Dict, List


def report_context_lines(environment: Dict[str, Any]) -> List[str]:
    """Keep the accepted plant and source revision visible beside PASS/FAIL."""
    lines = [
        f"- **Simulation mode**: `{environment.get('sim_mode', 'not recorded')}`",
        f"- **Actuator command topic**: `{environment.get('backend_command_topic', 'not recorded')}`",
        f"- **Source**: `{environment.get('git_commit', 'not recorded')}`; "
        f"dirty={environment.get('source_dirty', 'not recorded')}",
        f"- **Physical hardware tested**: `{environment.get('physical_hardware_tested', 'not recorded')}`",
    ]
    if environment.get('sim_mode') == 'kinematic':
        lines.append('- **Scope**: Kinematic plant only; not quadruped or physical-hardware acceptance.')
    return lines


def write_benchmark_reports(
    output_dir: str,
    scenarios: List[Dict[str, Any]],
    environment: Dict[str, Any],
) -> Dict[str, str]:
    """Persist structured JSON and human-readable Markdown benchmark reports."""
    os.makedirs(output_dir, exist_ok=True)
    json_path = os.path.join(output_dir, 'benchmark_report.json')
    md_path = os.path.join(output_dir, 'benchmark_report.md')

    passed_count = sum(1 for s in scenarios if s.get('passed') is True)
    total_count = len(scenarios)

    payload = {
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'environment': environment,
        'summary': {
            'total_scenarios': total_count,
            'passed': passed_count,
            'failed': total_count - passed_count,
            'all_passed': (total_count > 0 and passed_count == total_count),
        },
        'scenarios': scenarios,
    }
    with open(json_path, 'w', encoding='utf-8') as f:
        json.dump(payload, f, indent=2)

    lines = [
        '# Go2 EDU Intelligent Tracking — Quantitative E2E Benchmark Report',
        '',
        f"- **Generated (UTC)**: `{payload['generated_at_utc']}`",
        f"- **Environment**: `{environment.get('os', 'Ubuntu 22.04 WSL2')}` | "
        f"RMW: `{environment.get('rmw', 'rmw_fastrtps_cpp')}` | "
        f"Domain: `{environment.get('ros_domain_id', '92')}`",
        *report_context_lines(environment),
        f"- **Result**: **{passed_count}/{total_count} scenarios passed**",
        '',
        '## Scenario Summary',
        '',
        '| # | Scenario | Status | Visual FPS | Control Hz | P2C Latency (ms) | Dist Err (m) | Min Clear (m) | Collisions | Key Observed Check |',
        '| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |',
    ]

    for idx, sc in enumerate(scenarios, start=1):
        m = sc.get('metrics', {})
        status = 'PASS' if sc.get('passed') else 'FAIL'
        v_fps = f"{m['visual_fps']:.2f}" if isinstance(m.get('visual_fps'), (int, float)) else '-'
        c_hz = f"{m['control_hz']:.2f}" if isinstance(m.get('control_hz'), (int, float)) else '-'
        lat = f"{m['perception_to_control_ms']:.1f}" if isinstance(m.get('perception_to_control_ms'), (int, float)) else '-'
        derr = f"{m['avg_fused_distance_error_m']:.3f}" if isinstance(m.get('avg_fused_distance_error_m'), (int, float)) else '-'
        clr = f"{m['min_obstacle_clearance_m']:.3f}" if isinstance(m.get('min_obstacle_clearance_m'), (int, float)) else '-'
        col = str(m['collision_samples']) if 'collision_samples' in m else '-'
        note = str(sc.get('summary', ''))
        lines.append(
            f"| {idx} | {sc.get('name', '')} | **{status}** | {v_fps} | {c_hz} | {lat} | {derr} | {clr} | {col} | {note} |"
        )

    lines.extend(['', '## Detailed Measurements', ''])
    for sc in scenarios:
        lines.append(f"### {sc.get('name', 'Scenario')} (`{'PASS' if sc.get('passed') else 'FAIL'}`)")
        lines.append('')
        lines.append(f"- **Summary**: {sc.get('summary', '')}")
        if sc.get('assertions'):
            for k, v in sc['assertions'].items():
                lines.append(f"- `{k}`: `{v}`")
        if sc.get('metrics'):
            lines.append('- **Metrics**:')
            lines.append('```json')
            lines.append(json.dumps(sc['metrics'], indent=2))
            lines.append('```')
        lines.append('')

    with open(md_path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines))

    return {'json': json_path, 'markdown': md_path}
