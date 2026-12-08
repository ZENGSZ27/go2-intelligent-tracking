import React from 'react';

function buildPolyline(samples, key, width, height, minVal, maxVal) {
  if (!samples || samples.length < 2) return '';
  const span = Math.max(1e-5, maxVal - minVal);
  return samples
    .map((pt, idx) => {
      const x = (idx / Math.max(1, samples.length - 1)) * width;
      const val = Math.max(minVal, Math.min(maxVal, Number(pt[key] || 0)));
      const y = height - ((val - minVal) / span) * height;
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
}

function VelocityPlot({ title, samples, cmdKey, actKey, cmdColor, actColor, minVal, maxVal, unit }) {
  const w = 520;
  const h = 112;
  const zeroY = h - ((0 - minVal) / Math.max(1e-5, maxVal - minVal)) * h;
  const cmdPts = buildPolyline(samples, cmdKey, w, h, minVal, maxVal);
  const actPts = buildPolyline(samples, actKey, w, h, minVal, maxVal);
  const latest = samples.length ? samples[samples.length - 1] : { [cmdKey]: 0, [actKey]: 0 };

  return (
    <div
      style={{
        background: '#070c17',
        border: '1px solid var(--border-subtle)',
        borderRadius: '9px',
        padding: '8px 10px',
      }}
    >
      <div style={{ display: 'flex', justifyContent: 'space-between', fontSize: '11.5px', marginBottom: '4px' }}>
        <span style={{ fontWeight: 700, color: '#cbd5e1' }}>{title}</span>
        <span className="mono">
          <span style={{ color: cmdColor }}>cmd {Number(latest[cmdKey] || 0).toFixed(2)}</span>
          {' / '}
          <span style={{ color: actColor }}>act {Number(latest[actKey] || 0).toFixed(2)}</span> {unit}
        </span>
      </div>
      <svg viewBox={`0 0 ${w} ${h}`} style={{ width: '100%', height: '108px', display: 'block' }}>
        <line x1="0" y1={zeroY} x2={w} y2={zeroY} stroke="#334155" strokeDasharray="4 4" strokeWidth="1" />
        <line x1="0" y1="1" x2={w} y2="1" stroke="#1e293b" strokeWidth="1" />
        <line x1="0" y1={h - 1} x2={w} y2={h - 1} stroke="#1e293b" strokeWidth="1" />
        <text x="4" y="11" fill="#64748b" fontSize="9" fontFamily="monospace">
          +{maxVal.toFixed(1)}
        </text>
        <text x="4" y={h - 4} fill="#64748b" fontSize="9" fontFamily="monospace">
          {minVal.toFixed(1)}
        </text>
        {cmdPts && (
          <polyline
            fill="none"
            stroke={cmdColor}
            strokeWidth="2"
            strokeDasharray="6 3"
            points={cmdPts}
          />
        )}
        {actPts && <polyline fill="none" stroke={actColor} strokeWidth="2.4" points={actPts} />}
      </svg>
    </div>
  );
}

export default function VelocityChart({ telemetry }) {
  const history = telemetry?.velocity_history || [];
  const metrics = telemetry?.metrics || {};

  return (
    <section className="panel-card">
      <div className="panel-header">
        <h2 className="panel-title">3. Velocity Feedback Curve</h2>
        <div className="panel-actions mono" style={{ fontSize: '11px', color: 'var(--text-secondary)' }}>
          Ctrl: <strong>{Number(metrics.control_hz || 0).toFixed(1)} Hz</strong> · DistErr:{' '}
          <strong>{Number(metrics.distance_error_m || 0).toFixed(2)} m</strong>
        </div>
      </div>

      <div className="panel-body">
        <VelocityPlot
          title="Linear Velocity vx (cmd vs actual)"
          samples={history}
          cmdKey="cmd_vx"
          actKey="actual_vx"
          cmdColor="#22d3ee"
          actColor="#10b981"
          minVal={-0.35}
          maxVal={0.55}
          unit="m/s"
        />

        <VelocityPlot
          title="Angular Velocity wz (cmd vs actual)"
          samples={history}
          cmdKey="cmd_wz"
          actKey="actual_wz"
          cmdColor="#fbbf24"
          actColor="#a78bfa"
          minVal={-0.9}
          maxVal={0.9}
          unit="rad/s"
        />

        <div className="hud-strip mono">
          <span>
            Des (cmd_vel): vx={Number(metrics.cmd_vx || 0).toFixed(2)}, vy={Number(metrics.cmd_vy || 0).toFixed(2)}, wz=
            {Number(metrics.cmd_wz || 0).toFixed(2)}
          </span>
          <span>
            Act (odom): vx={Number(metrics.actual_vx || 0).toFixed(2)}, wz={Number(metrics.actual_wz || 0).toFixed(2)}
          </span>
        </div>
      </div>
    </section>
  );
}
