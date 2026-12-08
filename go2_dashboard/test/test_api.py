"""FastAPI REST, WebSocket telemetry, and MJPEG video stream tests."""

import time
from fastapi.testclient import TestClient

from go2_dashboard.models import TelemetrySnapshot
from go2_dashboard.server import create_app


def test_health_and_state_schema_in_mock_mode():
    app = create_app(mock_mode=True, runtime_mode='mock', ws_hz=20.0)
    with TestClient(app) as client:
        # Allow mock background thread a tick to populate frames/telemetry
        time.sleep(0.15)

        health = client.get('/api/health')
        assert health.status_code == 200
        hdata = health.json()
        assert hdata['status'] == 'ok'
        assert hdata['mode'] == 'mock'
        assert hdata['mock_mode'] is True
        assert hdata['ros_connected'] is True

        state = client.get('/api/state')
        assert state.status_code == 200
        sdata = state.json()
        parsed = TelemetrySnapshot(**sdata)
        assert parsed.mode == 'mock'
        assert parsed.system_mode == 'Mock'
        assert len(parsed.scan['points']) > 10
        assert parsed.detections['count'] >= 1
        assert parsed.metrics.visual_fps >= 0.0


def test_websocket_telemetry_streams_valid_json():
    app = create_app(mock_mode=True, runtime_mode='mock', ws_hz=20.0)
    with TestClient(app) as client:
        time.sleep(0.1)
        with client.websocket_connect('/ws/telemetry') as ws:
            msg1 = ws.receive_json()
            msg2 = ws.receive_json()
            TelemetrySnapshot(**msg1)
            TelemetrySnapshot(**msg2)
            assert msg2['timestamp'] >= msg1['timestamp']
            assert 'metrics' in msg2
            assert 'scan' in msg2
            assert 'behavior_state' in msg2
            assert 'safety_status' in msg2


def test_tracking_mode_lock_and_aux_estop_endpoints():
    app = create_app(mock_mode=True, runtime_mode='mock')
    with TestClient(app) as client:
        time.sleep(0.1)

        # Pause tracking
        r_pause = client.post('/api/tracking/mode', json={'command': 'pause'})
        assert r_pause.status_code == 200
        assert r_pause.json()['success'] is True
        assert r_pause.json()['state_name'] == 'PAUSED'

        # Invalid mode rejected cleanly
        r_bad = client.post('/api/tracking/mode', json={'command': 'fly_away'})
        assert r_bad.status_code == 422

        # Lock target ID 2
        r_lock = client.post(
            '/api/tracking/lock',
            json={'lock': True, 'target_id': 2, 'target_class': 'person', 'norm_x': -1.0, 'norm_y': -1.0},
        )
        assert r_lock.status_code == 200
        assert r_lock.json()['success'] is True
        assert r_lock.json()['locked_target_id'] == 2

        # Engage auxiliary E-stop
        r_estop = client.post('/api/safety/estop', json={'engage': True, 'reason': 'Unit test estop'})
        assert r_estop.status_code == 200
        assert r_estop.json()['success'] is True
        assert r_estop.json()['estop_active'] is True

        # Start command blocked while E-stopped
        r_blocked = client.post('/api/tracking/mode', json={'command': 'start'})
        assert r_blocked.status_code == 200
        assert r_blocked.json()['success'] is False

        # Release auxiliary E-stop
        r_rel = client.post('/api/safety/estop', json={'engage': False, 'reason': 'Clear test'})
        assert r_rel.status_code == 200
        assert r_rel.json()['success'] is True
        assert r_rel.json()['estop_active'] is False


def test_video_snapshot_and_mjpeg_stream():
    app = create_app(mock_mode=True, runtime_mode='mock', video_fps_limit=20.0)
    with TestClient(app) as client:
        time.sleep(0.12)
        snap = client.get('/api/video/snapshot.jpg')
        assert snap.status_code == 200
        assert snap.headers['content-type'] == 'image/jpeg'
        assert snap.content.startswith(b'\xff\xd8')
        assert snap.content.endswith(b'\xff\xd9')

        with client.stream('GET', '/api/video/mjpeg?source=auto&overlay=0&max_frames=2') as resp:
            assert resp.status_code == 200
            assert 'multipart/x-mixed-replace' in resp.headers['content-type']
            body = b''.join(resp.iter_bytes())
            assert body.count(b'--frame') == 2
            assert b'\xff\xd8' in body
            assert b'\xff\xd9' in body


def test_websocket_video_streams_jpeg():
    app = create_app(mock_mode=True, runtime_mode='mock', video_fps_limit=20.0)
    with TestClient(app) as client:
        time.sleep(0.1)
        with client.websocket_connect('/ws/video') as ws:
            frame = ws.receive_bytes()
            assert frame.startswith(b'\xff\xd8')
            assert frame.endswith(b'\xff\xd9')


def test_non_mock_mode_returns_503_when_ros_unavailable():
    app = create_app(mock_mode=False, manage_lifecycle=False)
    with TestClient(app) as client:
        res = client.post('/api/safety/estop', json={'engage': True, 'reason': 'check'})
        assert res.status_code == 503
