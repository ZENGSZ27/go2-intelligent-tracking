"""The real ROS fixed-size float arrays must survive raw evidence recording."""
import io
import json
from types import SimpleNamespace

from go2_interfaces.msg import TargetState
from go2_tests.v2_acceptance import V2Monitor
import go2_tests.v2_acceptance as acceptance
import pytest


def test_trace_records_ros_fixed_float32_bbox_without_losing_numbers():
    target = TargetState(bbox=[10., 20., 30., 40.])
    stream = io.StringIO()
    sink = SimpleNamespace(capture=True, elapsed=lambda: .1, trace=stream)
    V2Monitor.write(sink, 'detections', bbox=list(target.bbox))
    value = json.loads(stream.getvalue())
    assert value['bbox'] == [10., 20., 30., 40.]
    assert value['t'] == .1


def test_serial_guard_ignores_exited_zombie_but_never_touches_a_live_gazebo(tmp_path, monkeypatch):
    process = tmp_path/'1234'
    process.mkdir()
    (process/'comm').write_text('gzserver\n')
    (process/'stat').write_text('1234 (gzserver) Z 1 1234 0\n')
    monkeypatch.setattr(acceptance.Path, 'iterdir', lambda _: [process])
    acceptance.no_existing_gazebo()
    (process/'stat').write_text('1234 (gzserver) R 1 1234 0\n')
    with pytest.raises(RuntimeError, match='Existing live Gazebo'):
        acceptance.no_existing_gazebo(wait_wall=0.)
    assert (process/'comm').read_text() == 'gzserver\n'
