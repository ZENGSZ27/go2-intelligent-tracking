from go2_tests.report_writer import write_benchmark_reports


def test_markdown_pass_explicitly_identifies_kinematic_plant_and_actuator_topic(tmp_path):
    paths = write_benchmark_reports(str(tmp_path), [dict(name='v1_curve', passed=True)], {
        'sim_mode': 'kinematic', 'backend_command_topic': '/cmd_vel_planar',
        'git_commit': 'abc123', 'source_dirty': True, 'physical_hardware_tested': False,
    })
    report = tmp_path.joinpath('benchmark_report.md').read_text()
    assert '**Simulation mode**: `kinematic`' in report
    assert '**Actuator command topic**: `/cmd_vel_planar`' in report
    assert 'not quadruped or physical-hardware acceptance' in report
    assert 'abc123' in report and 'dirty=True' in report
