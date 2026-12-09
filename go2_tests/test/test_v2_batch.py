"""Exercise all three scene report writes without launching Gazebo."""
import json
import go2_tests.v2_acceptance as acceptance


def test_all_scene_round_numbers_survive_markdown_formatting(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '98')
    monkeypatch.setattr(acceptance, 'installed_model', lambda _: (None, {}))
    monkeypatch.setattr(acceptance, 'get_package_share_directory', lambda _: '/unused')
    monkeypatch.setattr(acceptance, 'provenance', lambda: dict(commit='test', source_dirty=False))
    monkeypatch.setattr(acceptance.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(acceptance.rclpy, 'try_shutdown', lambda: None)
    observed = []
    def scene(name, number, *args):
        observed.append(number)
        return dict(name=name, passed=True, failure_reasons=[], metrics={})
    monkeypatch.setattr(acceptance, 'run_scene', scene)
    assert acceptance.main(['--scenario', 'all', '--repetitions', '1', '--output-dir', str(tmp_path)]) == 0
    assert observed == [1, 1, 1]
    result = json.loads((tmp_path/'report.json').read_text())
    assert len(result['rounds']) == 3 and all(r['round'] == 1 for r in result['rounds'])


def test_start_waits_for_controller_to_receive_the_existing_track(monkeypatch):
    from types import SimpleNamespace
    monitor = SimpleNamespace(
        original_id=17, start_cli=object(),
        latest_behavior=SimpleNamespace(
            state=acceptance.BehaviorState.STATE_TRACKING, locked_target_id=17))
    calls = []
    def finish(client, _request):
        calls.append(client)
        return SimpleNamespace(
            success=len(calls) == 2,
            message='Wait for actual entities and manually lock the original first')
    monkeypatch.setattr(acceptance, '_call_service', lambda _, client, request: finish(client, request))
    acceptance.start_scene_when_tracking(monitor, SimpleNamespace(spin_once=lambda *, timeout_sec: None))
    assert calls == [monitor.start_cli, monitor.start_cli]


def test_interruption_preserves_completed_rows_without_fabricating_results(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '98')
    monkeypatch.setattr(acceptance, 'installed_model', lambda _: (None, {}))
    monkeypatch.setattr(acceptance, 'get_package_share_directory', lambda _: '/unused')
    monkeypatch.setattr(acceptance, 'provenance', lambda: dict(commit='test', source_dirty=False))
    monkeypatch.setattr(acceptance.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(acceptance.rclpy, 'try_shutdown', lambda: None)
    called = []

    def run(scene, number, *args):
        called.append(scene)
        if len(called) == 2:
            raise KeyboardInterrupt()
        return dict(name=scene, passed=True, failure_reasons=[], metrics={})

    monkeypatch.setattr(acceptance, 'run_scene', run)
    assert acceptance.main(['--output-dir', str(tmp_path)]) == 130
    report = json.loads((tmp_path/'report.json').read_text())
    assert called == ['crossing_open', 'blocked_corridor']
    assert len(report['rounds']) == 1
    assert not (tmp_path/'blocked_corridor_run_1.json').exists()
    assert json.loads((tmp_path/'interrupted.json').read_text())['completed_rounds'] == 1
