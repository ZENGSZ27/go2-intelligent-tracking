import React, { useState } from 'react';

export default function VideoFeedPanel({ telemetry, onLockTarget }) {
  const [source, setSource] = useState('auto');
  const [showOverlay, setShowOverlay] = useState(true);
  const [clickMarker, setClickMarker] = useState(null);
  const [streamError, setStreamError] = useState(false);

  const imgWidth = Number(telemetry?.image_size?.width || 640);
  const imgHeight = Number(telemetry?.image_size?.height || 360);
  const targets = telemetry?.detections?.targets || [];
  const lockedId = Number(telemetry?.behavior_state?.locked_target_id ?? -1);
  const activeTarget = telemetry?.target || {};
  const gesture = telemetry?.gesture || {};

  const handleStageClick = (evt) => {
    const rect = evt.currentTarget.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const normX = Math.max(0, Math.min(1, (evt.clientX - rect.left) / rect.width));
    const normY = Math.max(0, Math.min(1, (evt.clientY - rect.top) / rect.height));
    const px = normX * imgWidth;
    const py = normY * imgHeight;

    // Check if click landed inside a detected bbox
    const hit = targets.find((det) => {
      const [x1, y1, x2, y2] = det.bbox || [0, 0, 0, 0];
      return px >= x1 && px <= x2 && py >= y1 && py <= y2;
    });

    setClickMarker({ x: px, y: py, ts: Date.now() });
    window.setTimeout(() => setClickMarker(null), 900);

    onLockTarget({
      lock: true,
      target_id: hit ? Number(hit.target_id) : -1,
      target_class: hit?.class_name || 'person',
      norm_x: Number(normX.toFixed(4)),
      norm_y: Number(normY.toFixed(4)),
    });
  };

  const holdPct = Math.min(100, Math.round((Number(gesture.hold_duration || 0) / 1.0) * 100));

  return (
    <section className="panel-card">
      <div className="panel-header">
        <h2 className="panel-title">1. Live Visual Feed &amp; Target Selection</h2>
        <div className="panel-actions">
          <div className="btn-group">
            {['auto', 'raw', 'debug'].map((mode) => (
              <button
                key={mode}
                type="button"
                className={`btn-tab ${source === mode ? 'active' : ''}`}
                onClick={() => {
                  setStreamError(false);
                  setSource(mode);
                }}
              >
                {mode.toUpperCase()}
              </button>
            ))}
          </div>
          <button
            type="button"
            className={`btn-tab ${showOverlay ? 'active' : ''}`}
            style={{ border: '1px solid var(--border-subtle)' }}
            onClick={() => setShowOverlay((v) => !v)}
          >
            HUD {showOverlay ? 'ON' : 'OFF'}
          </button>
        </div>
      </div>

      <div className="panel-body">
        <div className="video-stage" onClick={handleStageClick} title="Click a target box or point to lock">
          <img
            src={`/api/video/mjpeg?source=${source}&overlay=0`}
            alt="Go2 front camera stream"
            onLoad={() => setStreamError(false)}
            onError={() => setStreamError(true)}
          />

          {showOverlay && (
            <svg
              className="video-svg-overlay"
              viewBox={`0 0 ${imgWidth} ${imgHeight}`}
              preserveAspectRatio="none"
            >
              {targets.map((det) => {
                const [x1, y1, x2, y2] = det.bbox || [0, 0, 0, 0];
                const w = Math.max(1, x2 - x1);
                const h = Math.max(1, y2 - y1);
                const isLocked = lockedId >= 0 && Number(det.target_id) === lockedId;
                const stroke = isLocked ? '#10b981' : '#38bdf8';
                const distStr = det.distance_valid ? `${Number(det.distance).toFixed(2)}m` : '?m';
                const label = `${isLocked ? 'LOCK ' : ''}#${det.target_id} ${det.class_name} ${(
                  Number(det.confidence || 0) * 100
                ).toFixed(0)}% · ${distStr}`;

                return (
                  <g key={`det-${det.target_id}`}>
                    <rect
                      x={x1}
                      y={y1}
                      width={w}
                      height={h}
                      fill={isLocked ? 'rgba(16, 185, 129, 0.08)' : 'rgba(56, 189, 248, 0.05)'}
                      stroke={stroke}
                      strokeWidth={isLocked ? 3 : 2}
                      strokeDasharray={det.tracking_status === 2 ? '6 4' : undefined}
                    />
                    <rect
                      x={x1}
                      y={Math.max(0, y1 - 20)}
                      width={Math.min(imgWidth - x1, Math.max(120, label.length * 6.8))}
                      height={19}
                      rx={3}
                      fill={isLocked ? 'rgba(6, 78, 59, 0.9)' : 'rgba(15, 23, 42, 0.86)'}
                    />
                    <text
                      x={x1 + 5}
                      y={Math.max(13, y1 - 6)}
                      fill={isLocked ? '#6ee7b7' : '#e2e8f0'}
                      fontSize="11"
                      fontFamily="monospace"
                      fontWeight="700"
                    >
                      {label}
                    </text>
                  </g>
                );
              })}

              {clickMarker && (
                <g>
                  <circle
                    cx={clickMarker.x}
                    cy={clickMarker.y}
                    r={16}
                    fill="none"
                    stroke="#22d3ee"
                    strokeWidth={2}
                  />
                  <circle cx={clickMarker.x} cy={clickMarker.y} r={3} fill="#22d3ee" />
                </g>
              )}
            </svg>
          )}

          {streamError && (
            <div
              style={{
                position: 'absolute',
                inset: 0,
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'center',
                background: 'rgba(6, 10, 19, 0.8)',
                color: '#94a3b8',
                fontSize: '12px',
              }}
            >
              Camera MJPEG reconnecting...
            </div>
          )}
        </div>

        <div className="hud-strip">
          <div>
            <span style={{ color: 'var(--text-secondary)' }}>Locked Target: </span>
            <span className="mono" style={{ fontWeight: 700, color: lockedId >= 0 ? '#34d399' : '#94a3b8' }}>
              {lockedId >= 0
                ? `#${lockedId} (${activeTarget.class_name || 'person'}) · conf ${Number(
                    activeTarget.confidence || 0
                  ).toFixed(2)} · dist ${
                    activeTarget.distance_valid ? `${Number(activeTarget.distance).toFixed(2)}m` : 'FALLBACK'
                  } · ReID ${Number(activeTarget.reid_similarity || 0).toFixed(2)}`
                : 'None (click video box to lock)'}
            </span>
          </div>

          <div style={{ display: 'flex', alignItems: 'center', gap: '8px' }}>
            <span style={{ color: 'var(--text-secondary)' }}>Gesture:</span>
            <span
              className={`status-badge ${
                gesture.triggered
                  ? 'badge-emerald'
                  : gesture.gesture_code > 0
                  ? 'badge-cyan'
                  : 'badge-slate'
              }`}
              style={{ padding: '2px 8px', fontSize: '11px' }}
            >
              {gesture.gesture_name || 'NONE'}
              {gesture.gesture_code > 0 ? ` (${holdPct}%)` : ''}
            </span>
          </div>
        </div>
      </div>
    </section>
  );
}
