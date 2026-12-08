import { useEffect, useRef, useState } from 'react';

export const EMPTY_TELEMETRY = {
  timestamp: 0,
  mode: 'ros2',
  system_mode: 'Simulation',
  connection_status: 'Waiting',
  ros_connected: false,
  image_size: { width: 640, height: 360 },
  metrics: {
    visual_fps: 0,
    control_hz: 0,
    pipeline_latency_ms: 0,
    distance_error_m: 0,
    cmd_vx: 0,
    cmd_vy: 0,
    cmd_wz: 0,
    actual_vx: 0,
    actual_vy: 0,
    actual_wz: 0,
  },
  target: {
    target_id: -1,
    class_name: '',
    confidence: 0,
    bbox: [0, 0, 0, 0],
    distance: 0,
    bearing: 0,
    velocity: { x: 0, y: 0, z: 0 },
    position_3d: { x: 0, y: 0, z: 0 },
    distance_valid: false,
    tracking_status: 0,
    tracking_status_name: 'NONE',
    reid_similarity: 0,
  },
  detections: { count: 0, targets: [] },
  gesture: {
    gesture_name: 'NONE',
    gesture_code: 0,
    gesture_code_name: 'NONE',
    finger_count: 0,
    confidence: 0,
    hold_duration: 0,
    triggered: false,
    point_x_norm: 0,
    point_y_norm: 0,
  },
  behavior_state: {
    state: 0,
    state_name: 'IDLE',
    locked_target_id: -1,
    target_class: '',
    target_distance: 0,
    target_bearing: 0,
    state_elapsed_sec: 0,
    status_reason: 'Connecting...',
  },
  safety_status: {
    estop_active: false,
    safe_to_move: true,
    risk_level: 0,
    risk_level_name: 'NORMAL',
    min_obstacle_distance: 99.9,
    speed_scale: 1,
    cmd_timeout: false,
    sensor_timeout: false,
    lidar_fusion_fallback: false,
    active_reason: 'Nominal',
  },
  odom: { x: 0, y: 0, yaw: 0, vx: 0, vy: 0, wz: 0 },
  scan: { angle_min: -3.1416, angle_max: 3.1416, min_range: null, points: [], source: 'none' },
  trail: [],
  velocity_history: [],
  logs: [],
};

export function behaviorBadgeClass(stateName) {
  switch (stateName) {
    case 'TRACKING':
      return 'badge-emerald';
    case 'OCCLUDED_PREDICT':
      return 'badge-amber';
    case 'SEARCHING':
      return 'badge-cyan';
    case 'ESTOP':
    case 'FAULT':
      return 'badge-red';
    default:
      return 'badge-slate';
  }
}

export function safetyBadgeClass(safety) {
  if (!safety) return 'badge-slate';
  if (safety.estop_active || safety.risk_level >= 2) return 'badge-red';
  if (safety.risk_level === 1 || safety.cmd_timeout || safety.sensor_timeout) return 'badge-amber';
  return 'badge-emerald';
}

export function useTelemetryStream() {
  const [telemetry, setTelemetry] = useState(EMPTY_TELEMETRY);
  const [wsConnected, setWsConnected] = useState(false);
  const retryRef = useRef(500);

  useEffect(() => {
    let closed = false;
    let ws = null;
    let timer = null;

    // Fetch initial snapshot immediately so UI renders before first WS tick
    fetch('/api/state')
      .then((res) => (res.ok ? res.json() : null))
      .then((data) => {
        if (!closed && data) {
          setTelemetry(data);
        }
      })
      .catch(() => {});

    const connect = () => {
      if (closed) return;
      const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
      const url = `${proto}//${window.location.host}/ws/telemetry`;
      ws = new WebSocket(url);

      ws.onopen = () => {
        if (closed) return;
        setWsConnected(true);
        retryRef.current = 500;
      };

      ws.onmessage = (event) => {
        if (closed) return;
        try {
          const payload = JSON.parse(event.data);
          setTelemetry(payload);
        } catch {
          // Ignore malformed packet
        }
      };

      ws.onclose = () => {
        if (closed) return;
        setWsConnected(false);
        const delay = retryRef.current;
        retryRef.current = Math.min(2500, retryRef.current * 1.5);
        timer = window.setTimeout(connect, delay);
      };

      ws.onerror = () => {
        try {
          ws.close();
        } catch {
          // ignore
        }
      };
    };

    connect();

    return () => {
      closed = true;
      if (timer) window.clearTimeout(timer);
      if (ws) {
        try {
          ws.close();
        } catch {
          // ignore
        }
      }
    };
  }, []);

  return { telemetry, wsConnected };
}

async function postJson(url, body) {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    throw new Error(data.detail || data.message || `HTTP ${res.status}`);
  }
  return data;
}

export function postTrackingMode(command) {
  return postJson('/api/tracking/mode', { command });
}

export function postTargetLock(payload) {
  return postJson('/api/tracking/lock', payload);
}

export function postSafetyEstop(engage, reason) {
  return postJson('/api/safety/estop', { engage, reason });
}
