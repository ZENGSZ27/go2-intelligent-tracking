import React, { useState } from 'react';
import HeaderBar from './components/HeaderBar.jsx';
import VideoFeedPanel from './components/VideoFeedPanel.jsx';
import LidarMapCanvas from './components/LidarMapCanvas.jsx';
import VelocityChart from './components/VelocityChart.jsx';
import ControlLogPanel from './components/ControlLogPanel.jsx';
import {
  postSafetyEstop,
  postTargetLock,
  postTrackingMode,
  useTelemetryStream,
} from './utils/telemetry.js';

export default function App() {
  const { telemetry, wsConnected } = useTelemetryStream();
  const [busy, setBusy] = useState(false);
  const [actionNotice, setActionNotice] = useState('');

  const runAction = async (fn, label) => {
    setBusy(true);
    try {
      const res = await fn();
      setActionNotice(`${label}: ${res.message || (res.success ? 'OK' : 'Rejected')}`);
    } catch (err) {
      setActionNotice(`${label} failed: ${err.message}`);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="app-shell">
      <HeaderBar telemetry={telemetry} wsConnected={wsConnected} />

      <main className="dashboard-grid">
        <VideoFeedPanel
          telemetry={telemetry}
          onLockTarget={(payload) => runAction(() => postTargetLock(payload), 'Target lock')}
        />

        <LidarMapCanvas telemetry={telemetry} />

        <VelocityChart telemetry={telemetry} />

        <ControlLogPanel
          telemetry={telemetry}
          busy={busy}
          actionNotice={actionNotice}
          onModeCommand={(command) => runAction(() => postTrackingMode(command), `Mode(${command})`)}
          onLockTarget={(payload) =>
            runAction(() => postTargetLock(payload), payload.lock ? 'Lock target' : 'Unlock target')
          }
          onSafetyEstop={(engage, reason) =>
            runAction(() => postSafetyEstop(engage, reason), engage ? 'Aux E-Stop' : 'Release Aux E-Stop')
          }
        />
      </main>
    </div>
  );
}
