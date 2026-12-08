import React, { useEffect, useRef, useState } from 'react';

export default function LidarMapCanvas({ telemetry }) {
  const wrapRef = useRef(null);
  const canvasRef = useRef(null);
  const [frameMode, setFrameMode] = useState('robot'); // 'robot' | 'odom'
  const [rangeMeters, setRangeMeters] = useState(5.0);

  useEffect(() => {
    const wrap = wrapRef.current;
    const canvas = canvasRef.current;
    if (!wrap || !canvas) return;

    const draw = () => {
      const rect = wrap.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return;
      const dpr = window.devicePixelRatio || 1;
      canvas.width = Math.round(rect.width * dpr);
      canvas.height = Math.round(rect.height * dpr);

      const ctx = canvas.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      const w = rect.width;
      const h = rect.height;
      ctx.fillStyle = '#070c17';
      ctx.fillRect(0, 0, w, h);

      const odom = telemetry?.odom || { x: 0, y: 0, yaw: 0 };
      const scan = telemetry?.scan || { points: [] };
      const trail = telemetry?.trail || [];
      const target = telemetry?.target || {};
      const behavior = telemetry?.behavior_state || {};

      const cx = w / 2;
      const cy = h * 0.54;
      const scale = Math.min(w, h) / (rangeMeters * 2.2);

      // ROS base_footprint (+X forward = up, +Y left = left) -> Canvas
      const toScreen = (rx, ry) => [cx - ry * scale, cy - rx * scale];

      const odomToRobot = (ox, oy) => {
        const dx = ox - odom.x;
        const dy = oy - odom.y;
        const c = Math.cos(odom.yaw);
        const s = Math.sin(odom.yaw);
        return [c * dx + s * dy, -s * dx + c * dy];
      };

      const worldOrigin = frameMode === 'odom' ? [odom.x, odom.y] : [0, 0];

      // Polar grid rings
      ctx.strokeStyle = 'rgba(51, 65, 85, 0.55)';
      ctx.lineWidth = 1;
      ctx.font = '10px monospace';
      ctx.fillStyle = '#64748b';
      for (let r = 1; r <= Math.ceil(rangeMeters); r += 1) {
        const rad = r * scale;
        ctx.beginPath();
        ctx.arc(cx, cy, rad, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillText(`${r}m`, cx + 4, cy - rad + 11);
      }

      // Crosshairs
      ctx.strokeStyle = 'rgba(51, 65, 85, 0.45)';
      ctx.beginPath();
      ctx.moveTo(cx, 12);
      ctx.lineTo(cx, h - 12);
      ctx.moveTo(12, cy);
      ctx.lineTo(w - 12, cy);
      ctx.stroke();

      // Safety slowdown (0.90m) & stop (0.46m) & omni-stop (0.28m) rings around robot
      const [robScreenX, robScreenY] =
        frameMode === 'robot' ? [cx, cy] : toScreen(odom.x - worldOrigin[0], odom.y - worldOrigin[1]);

      ctx.save();
      ctx.setLineDash([5, 4]);
      ctx.strokeStyle = 'rgba(245, 158, 11, 0.55)';
      ctx.beginPath();
      ctx.arc(robScreenX, robScreenY, 0.9 * scale, 0, Math.PI * 2);
      ctx.stroke();

      ctx.strokeStyle = 'rgba(239, 68, 68, 0.72)';
      ctx.beginPath();
      ctx.arc(robScreenX, robScreenY, 0.46 * scale, 0, Math.PI * 2);
      ctx.stroke();

      ctx.setLineDash([2, 3]);
      ctx.strokeStyle = 'rgba(248, 113, 113, 0.5)';
      ctx.beginPath();
      ctx.arc(robScreenX, robScreenY, 0.28 * scale, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();

      // Robot odom trail
      if (trail.length > 1) {
        ctx.strokeStyle = 'rgba(6, 182, 212, 0.65)';
        ctx.lineWidth = 2;
        ctx.beginPath();
        trail.forEach(([tx, ty], idx) => {
          const [rx, ry] = frameMode === 'robot' ? odomToRobot(tx, ty) : [tx - worldOrigin[0], ty - worldOrigin[1]];
          const [sx, sy] = toScreen(rx, ry);
          if (idx === 0) ctx.moveTo(sx, sy);
          else ctx.lineTo(sx, sy);
        });
        ctx.stroke();
      }

      // Scan obstacle points
      const pts = scan.points || [];
      for (let i = 0; i < pts.length; i += 1) {
        const [ang, r] = pts[i];
        const lx = r * Math.cos(ang);
        const ly = r * Math.sin(ang);
        let rx = lx;
        let ry = ly;
        if (frameMode === 'odom') {
          const c = Math.cos(odom.yaw);
          const s = Math.sin(odom.yaw);
          rx = c * lx - s * ly;
          ry = s * lx + c * ly;
        }
        const [sx, sy] = toScreen(rx, ry);
        if (r < 0.46) ctx.fillStyle = '#ef4444';
        else if (r < 0.9) ctx.fillStyle = '#f59e0b';
        else ctx.fillStyle = '#38bdf8';
        ctx.fillRect(sx - 2, sy - 2, 4, 4);
      }

      // Locked / tracked target marker
      const hasTarget =
        Number(target?.target_id ?? -1) >= 0 &&
        (target?.distance_valid || (Number(target?.distance || 0) > 0 && behavior?.state === 2));
      if (hasTarget) {
        const txLocal =
          Math.abs(Number(target?.position_3d?.x || 0)) > 1e-3 ||
          Math.abs(Number(target?.position_3d?.y || 0)) > 1e-3
            ? Number(target.position_3d.x)
            : Number(target.distance) * Math.cos(Number(target.bearing || 0));
        const tyLocal =
          Math.abs(Number(target?.position_3d?.x || 0)) > 1e-3 ||
          Math.abs(Number(target?.position_3d?.y || 0)) > 1e-3
            ? Number(target.position_3d.y)
            : Number(target.distance) * Math.sin(Number(target.bearing || 0));

        let rx = txLocal;
        let ry = tyLocal;
        if (frameMode === 'odom') {
          const c = Math.cos(odom.yaw);
          const s = Math.sin(odom.yaw);
          rx = c * txLocal - s * tyLocal;
          ry = s * txLocal + c * tyLocal;
        }
        const [tsx, tsy] = toScreen(rx, ry);

        // Tracking tether line
        ctx.save();
        ctx.setLineDash([4, 4]);
        ctx.strokeStyle = target.distance_valid ? 'rgba(16, 185, 129, 0.7)' : 'rgba(245, 158, 11, 0.7)';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(robScreenX, robScreenY);
        ctx.lineTo(tsx, tsy);
        ctx.stroke();
        ctx.restore();

        // Target circle & velocity vector
        ctx.fillStyle = target.distance_valid ? '#10b981' : '#f59e0b';
        ctx.beginPath();
        ctx.arc(tsx, tsy, 7, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = '#ecfdf5';
        ctx.lineWidth = 2;
        ctx.stroke();

        ctx.fillStyle = '#a7f3d0';
        ctx.font = 'bold 11px monospace';
        ctx.fillText(`T#${target.target_id} (${Number(target.distance || 0).toFixed(2)}m)`, tsx + 10, tsy - 6);
      }

      // Go2 robot chassis footprint (0.70m L x 0.36m W)
      ctx.save();
      ctx.translate(robScreenX, robScreenY);
      if (frameMode === 'odom') {
        ctx.rotate(-odom.yaw);
      }
      const lenPx = Math.max(18, 0.7 * scale);
      const widPx = Math.max(10, 0.36 * scale);
      ctx.fillStyle = 'rgba(30, 41, 59, 0.92)';
      ctx.strokeStyle = '#22d3ee';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.rect(-widPx / 2, -lenPx / 2, widPx, lenPx);
      ctx.fill();
      ctx.stroke();

      // Forward heading arrow
      ctx.fillStyle = '#22d3ee';
      ctx.beginPath();
      ctx.moveTo(0, -lenPx / 2 - 7);
      ctx.lineTo(-6, -lenPx / 2 + 4);
      ctx.lineTo(6, -lenPx / 2 + 4);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    };

    draw();
    const ro = new ResizeObserver(draw);
    ro.observe(wrap);
    return () => ro.disconnect();
  }, [telemetry, frameMode, rangeMeters]);

  const minRange = telemetry?.scan?.min_range;

  return (
    <section className="panel-card">
      <div className="panel-header">
        <h2 className="panel-title">2. 2D LiDAR &amp; Local Trajectory Canvas</h2>
        <div className="panel-actions">
          <div className="btn-group">
            <button
              type="button"
              className={`btn-tab ${frameMode === 'robot' ? 'active' : ''}`}
              onClick={() => setFrameMode('robot')}
            >
              ROBOT
            </button>
            <button
              type="button"
              className={`btn-tab ${frameMode === 'odom' ? 'active' : ''}`}
              onClick={() => setFrameMode('odom')}
            >
              ODOM
            </button>
          </div>
          <div className="btn-group">
            {[3, 5, 8].map((r) => (
              <button
                key={r}
                type="button"
                className={`btn-tab ${rangeMeters === r ? 'active' : ''}`}
                onClick={() => setRangeMeters(r)}
              >
                {r}m
              </button>
            ))}
          </div>
        </div>
      </div>

      <div className="panel-body">
        <div className="canvas-wrap" ref={wrapRef}>
          <canvas ref={canvasRef} />
        </div>
        <div className="hud-strip">
          <span className="mono" style={{ color: 'var(--text-secondary)' }}>
            Rings: <span style={{ color: '#ef4444' }}>0.46m stop</span> ·{' '}
            <span style={{ color: '#f59e0b' }}>0.90m slow</span> ·{' '}
            <span style={{ color: '#22d3ee' }}>trail</span> ·{' '}
            <span style={{ color: '#10b981' }}>target</span>
          </span>
          <span className="mono">
            Min Obs: <strong>{minRange != null ? `${Number(minRange).toFixed(2)} m` : '--'}</strong> · Points:{' '}
            <strong>{(telemetry?.scan?.points || []).length}</strong>
          </span>
        </div>
      </div>
    </section>
  );
}
