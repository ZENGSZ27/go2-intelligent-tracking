import React, { useState } from 'react';

export default function ControlLogPanel({
  telemetry,
  busy,
  actionNotice,
  onModeCommand,
  onLockTarget,
  onSafetyEstop,
}) {
  const [targetIdInput, setTargetIdInput] = useState('1');
  const [alertsOnly, setAlertsOnly] = useState(false);

  const safety = telemetry?.safety_status || {};
  const estopActive = Boolean(safety.estop_active);
  const logs = telemetry?.logs || [];
  const filteredLogs = alertsOnly
    ? logs.filter((entry) => entry.level !== 'info')
    : logs;

  const handleLockIdSubmit = (evt) => {
    evt.preventDefault();
    const parsed = Number.parseInt(targetIdInput, 10);
    onLockTarget({
      lock: true,
      target_id: Number.isNaN(parsed) ? -1 : parsed,
      target_class: 'person',
      norm_x: -1.0,
      norm_y: -1.0,
    });
  };

  return (
    <section className="panel-card">
      <div className="panel-header">
        <h2 className="panel-title">4. Controls &amp; Event Logs</h2>
        <div className="panel-actions">
          <div className="btn-group">
            <button
              type="button"
              className={`btn-tab ${!alertsOnly ? 'active' : ''}`}
              onClick={() => setAlertsOnly(false)}
            >
              ALL LOGS
            </button>
            <button
              type="button"
              className={`btn-tab ${alertsOnly ? 'active' : ''}`}
              onClick={() => setAlertsOnly(true)}
            >
              ALERTS
            </button>
          </div>
        </div>
      </div>

      <div className="panel-body">
        <div className="control-grid">
          <button
            type="button"
            className="action-btn primary"
            disabled={busy}
            onClick={() => onModeCommand('start')}
          >
            Start
          </button>
          <button
            type="button"
            className="action-btn warn"
            disabled={busy}
            onClick={() => onModeCommand('pause')}
          >
            Pause
          </button>
          <button
            type="button"
            className="action-btn primary"
            disabled={busy}
            onClick={() => onModeCommand('resume')}
          >
            Resume
          </button>
          <button
            type="button"
            className="action-btn cyan"
            disabled={busy}
            onClick={() => onModeCommand('search')}
          >
            Search
          </button>
          <button
            type="button"
            className="action-btn"
            disabled={busy}
            onClick={() => onModeCommand('stop')}
          >
            Stop
          </button>
        </div>

        <form className="lock-row" onSubmit={handleLockIdSubmit}>
          <label htmlFor="target-id-input" style={{ fontSize: '12px', color: 'var(--text-secondary)' }}>
            Target ID:
          </label>
          <input
            id="target-id-input"
            type="number"
            className="text-input mono"
            value={targetIdInput}
            onChange={(e) => setTargetIdInput(e.target.value)}
            min="-1"
          />
          <button type="submit" className="action-btn cyan" disabled={busy}>
            Lock ID
          </button>
          <button
            type="button"
            className="action-btn"
            disabled={busy}
            onClick={() =>
              onLockTarget({
                lock: true,
                target_id: -1,
                target_class: 'person',
                norm_x: -1.0,
                norm_y: -1.0,
              })
            }
          >
            Auto-Lock Person
          </button>
          <button
            type="button"
            className="action-btn"
            disabled={busy}
            onClick={() =>
              onLockTarget({
                lock: false,
                target_id: -1,
                target_class: '',
                norm_x: -1.0,
                norm_y: -1.0,
              })
            }
          >
            Unlock
          </button>
        </form>

        <div className={`estop-box ${estopActive ? 'engaged' : ''}`}>
          <div className="estop-note">
            <strong>AUXILIARY WEB E-STOP</strong> — Software safety latch only. Never replaces physical hardware E-stop
            or the independent 50 Hz watchdog.
          </div>
          <button
            type="button"
            className={`estop-btn ${estopActive ? 'release' : ''}`}
            disabled={busy}
            onClick={() =>
              onSafetyEstop(
                !estopActive,
                estopActive ? 'Released from web dashboard' : 'Engaged from web dashboard auxiliary button'
              )
            }
          >
            {estopActive ? 'RELEASE AUX E-STOP' : 'AUXILIARY E-STOP'}
          </button>
        </div>

        {actionNotice && <div className="feedback-banner mono">{actionNotice}</div>}

        <div className="log-list" role="log" aria-live="polite">
          {filteredLogs.length === 0 ? (
            <div style={{ color: 'var(--text-muted)', fontSize: '12px', padding: '8px' }}>
              No event logs recorded yet.
            </div>
          ) : (
            [...filteredLogs].reverse().map((entry) => (
              <div key={entry.id} className={`log-item ${entry.level}`}>
                <span className="log-time mono">{entry.time_str}</span>
                <span className={`log-level lvl-${entry.level}`}>{entry.level}</span>
                <span className="mono" style={{ color: '#94a3b8', flexShrink: 0 }}>
                  [{entry.source}]
                </span>
                <span>{entry.message}</span>
              </div>
            ))
          )}
        </div>
      </div>
    </section>
  );
}
