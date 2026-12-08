import React from 'react';
import { behaviorBadgeClass, safetyBadgeClass } from '../utils/telemetry.js';

export default function HeaderBar({ telemetry, wsConnected }) {
  const {
    connection_status: connStatus,
    system_mode: systemMode,
    metrics,
    target,
    odom,
    behavior_state: behavior,
    safety_status: safety,
  } = telemetry;

  const isOnline = wsConnected && connStatus === 'Online';
  const connBadgeClass = isOnline ? 'badge-emerald' : wsConnected ? 'badge-amber' : 'badge-red';
  const connLabel = !wsConnected ? 'WS Offline' : `${connStatus} · ${systemMode}`;

  const targetDist =
    target?.distance_valid && Number(target?.distance) > 0
      ? `${Number(target.distance).toFixed(2)} m`
      : behavior?.target_distance > 0 && behavior?.state === 1
      ? `${Number(behavior.target_distance).toFixed(2)} m`
      : '--';

  const robotSpeed = Math.hypot(Number(odom?.vx || 0), Number(odom?.vy || 0));

  let safetyLabel = safety?.risk_level_name || 'NORMAL';
  if (safety?.estop_active) {
    safetyLabel = 'AUX ESTOP';
  } else if (safety?.sensor_timeout) {
    safetyLabel = 'SENSOR TIMEOUT';
  } else if (safety?.cmd_timeout) {
    safetyLabel = 'CMD TIMEOUT';
  }

  return (
    <header className="header-bar">
      <div className="brand-group">
        <div className="brand-dot" />
        <div>
          <h1 className="brand-title">Go2 Intelligent Tracking Console</h1>
          <div className="brand-sub">Unitree Go2 EDU · Perception · Fusion · Safety Supervisor</div>
        </div>
      </div>

      <div className="header-badges">
        <span className={`status-badge ${connBadgeClass}`}>{connLabel}</span>

        <div className="kpi-pill">
          <span className="kpi-label">Visual FPS</span>
          <span className="kpi-value mono">{Number(metrics?.visual_fps || 0).toFixed(1)}</span>
        </div>

        <div className="kpi-pill">
          <span className="kpi-label">Target Dist</span>
          <span className="kpi-value mono">{targetDist}</span>
        </div>

        <div className="kpi-pill">
          <span className="kpi-label">Speed</span>
          <span className="kpi-value mono">{robotSpeed.toFixed(2)} m/s</span>
        </div>

        <div className="kpi-pill">
          <span className="kpi-label">Latency</span>
          <span className="kpi-value mono">{Number(metrics?.pipeline_latency_ms || 0).toFixed(1)} ms</span>
        </div>

        <span className={`status-badge ${behaviorBadgeClass(behavior?.state_name)}`}>
          {behavior?.state_name || 'IDLE'}
        </span>

        <span className={`status-badge ${safetyBadgeClass(safety)}`}>
          Safety: {safetyLabel}
        </span>
      </div>
    </header>
  );
}
