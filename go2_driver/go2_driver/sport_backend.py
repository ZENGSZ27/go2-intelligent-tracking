"""Safety-interlocked Unitree Go2 EDU SportClient backend and velocity controller."""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Tuple


API_ID_DAMP = 1001
API_ID_BALANCESTAND = 1002
API_ID_STOPMOVE = 1003
API_ID_MOVE = 1008

SPORT_REQUEST_TOPIC = '/api/sport/request'
LOWCMD_TOPIC = '/lowcmd'
FORBIDDEN_TOPICS = (LOWCMD_TOPIC,)


class HardwareTxBlockedError(RuntimeError):
    """Raised when physical SDK2/hardware TX or /lowcmd is attempted while blocked."""


@dataclass(frozen=True)
class RealVelocityLimits:
    """Physical Go2 EDU velocity envelope (ARCHITECTURE_SPEC.md Section 6)."""

    vx_min: float = -0.20
    vx_max: float = 0.30
    vy_max: float = 0.15
    wz_max: float = 0.50
    deadband: float = 0.01


@dataclass(frozen=True)
class SportCall:
    """Recorded SportClient API call for dry-run verification."""

    api_id: int
    name: str
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    mono_time: float = 0.0


def assert_high_level_only(topic_name: str) -> None:
    """Ensure low-level motor command topics (/lowcmd) are strictly forbidden."""
    norm = str(topic_name).strip()
    if norm in FORBIDDEN_TOPICS or 'lowcmd' in norm.lower():
        raise HardwareTxBlockedError(
            f'Forbidden low-level motor topic "{topic_name}" is strictly blocked.'
        )


def clamp_real_twist(
    vx: float,
    vy: float,
    wz: float,
    limits: RealVelocityLimits = RealVelocityLimits(),
) -> Tuple[float, float, float]:
    """Sanitize non-finite Twist components, clamp to hardware envelope, and apply deadband."""
    svx = 0.0 if not math.isfinite(vx) else max(limits.vx_min, min(limits.vx_max, float(vx)))
    svy = 0.0 if not math.isfinite(vy) else max(-limits.vy_max, min(limits.vy_max, float(vy)))
    swz = 0.0 if not math.isfinite(wz) else max(-limits.wz_max, min(limits.wz_max, float(wz)))

    if abs(svx) < limits.deadband:
        svx = 0.0
    if abs(svy) < limits.deadband:
        svy = 0.0
    if abs(swz) < limits.deadband:
        swz = 0.0
    return svx, svy, swz


def build_sport_request_payload(
    api_id: int, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0
) -> Dict[str, Any]:
    """Build ROS 2 unitree_api/msg/Request payload matching official SportClient schema."""
    if int(api_id) == API_ID_MOVE:
        param = json.dumps(
            {'x': round(float(vx), 4), 'y': round(float(vy), 4), 'z': round(float(wz), 4)},
            separators=(',', ':'),
        )
    else:
        param = ''
    return {'api_id': int(api_id), 'parameter': param}


class BaseSportBackend:
    """Abstract high-level Unitree SportClient backend."""

    name: str = 'base'

    def move(self, vx: float, vy: float, wz: float) -> int:
        raise NotImplementedError

    def stop_move(self) -> int:
        raise NotImplementedError

    def balance_stand(self) -> int:
        raise NotImplementedError

    def damp(self) -> int:
        raise NotImplementedError

    def close(self) -> None:
        pass


class DryRunSportBackend(BaseSportBackend):
    """Deterministic stub backend recording SportClient calls for tests and offline dry runs."""

    name: str = 'dry_run'

    def __init__(self, return_code: int = 0):
        self.return_code = int(return_code)
        self.history: List[SportCall] = []
        self.move_count = 0
        self.stop_count = 0
        self.balance_stand_count = 0
        self.damp_count = 0
        self.last_cmd: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    def move(self, vx: float, vy: float, wz: float) -> int:
        self.move_count += 1
        self.last_cmd = (float(vx), float(vy), float(wz))
        self.history.append(
            SportCall(API_ID_MOVE, 'Move', float(vx), float(vy), float(wz), time.monotonic())
        )
        return self.return_code

    def stop_move(self) -> int:
        self.stop_count += 1
        self.last_cmd = (0.0, 0.0, 0.0)
        self.history.append(
            SportCall(API_ID_STOPMOVE, 'StopMove', 0.0, 0.0, 0.0, time.monotonic())
        )
        return self.return_code

    def balance_stand(self) -> int:
        self.balance_stand_count += 1
        self.history.append(
            SportCall(API_ID_BALANCESTAND, 'BalanceStand', 0.0, 0.0, 0.0, time.monotonic())
        )
        return self.return_code

    def damp(self) -> int:
        self.damp_count += 1
        self.last_cmd = (0.0, 0.0, 0.0)
        self.history.append(
            SportCall(API_ID_DAMP, 'Damp', 0.0, 0.0, 0.0, time.monotonic())
        )
        return self.return_code


class Sdk2SportBackend(BaseSportBackend):
    """Unitree SDK2 Python SportClient backend."""

    name: str = 'sdk2'

    def __init__(
        self,
        net_iface: str = 'eth0',
        domain_id: int = 0,
        timeout_sec: float = 0.45,
        disable_onboard_obstacle_avoidance: bool = False,
        sport_client: Optional[Any] = None,
    ):
        self._client = sport_client
        if self._client is None:
            sdk_repo = os.path.expanduser('~/unitree_go2w_ws/unitree_sdk2_python')
            if os.path.isdir(sdk_repo) and sdk_repo not in sys.path:
                sys.path.append(sdk_repo)

            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.go2.sport.sport_client import SportClient

            ChannelFactoryInitialize(int(domain_id), str(net_iface))
            if disable_onboard_obstacle_avoidance:
                try:
                    from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import (
                        ObstaclesAvoidClient,
                    )

                    oac = ObstaclesAvoidClient()
                    oac.SetTimeout(1.0)
                    oac.Init()
                    if oac.SwitchGet() == (0, True):
                        oac.UseRemoteCommandFromApi(False)
                        oac.SwitchSet(False)
                except Exception:
                    pass

            self._client = SportClient()
            self._client.SetTimeout(float(timeout_sec))
            self._client.Init()

    def move(self, vx: float, vy: float, wz: float) -> int:
        return int(self._client.Move(float(vx), float(vy), float(wz)))

    def stop_move(self) -> int:
        # Non-blocking zero Move before RPC StopMove matches proven go2w_ws pattern.
        try:
            self._client.Move(0.0, 0.0, 0.0)
        except Exception:
            pass
        return int(self._client.StopMove())

    def balance_stand(self) -> int:
        return int(self._client.BalanceStand())

    def damp(self) -> int:
        try:
            self._client.Move(0.0, 0.0, 0.0)
        except Exception:
            pass
        return int(self._client.Damp())


class Ros2SportRequestBackend(BaseSportBackend):
    """ROS 2 /api/sport/request (unitree_api/msg/Request) SportClient backend."""

    name: str = 'ros2_sport_request'

    def __init__(self, publish_fn: Callable[[int, str, int], None]):
        self._publish_fn = publish_fn
        self._req_id = 0

    def _emit(self, api_id: int, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> int:
        self._req_id += 1
        payload = build_sport_request_payload(api_id, vx, vy, wz)
        self._publish_fn(payload['api_id'], payload['parameter'], self._req_id)
        return 0

    def move(self, vx: float, vy: float, wz: float) -> int:
        return self._emit(API_ID_MOVE, vx, vy, wz)

    def stop_move(self) -> int:
        return self._emit(API_ID_STOPMOVE)

    def balance_stand(self) -> int:
        return self._emit(API_ID_BALANCESTAND)

    def damp(self) -> int:
        return self._emit(API_ID_DAMP)


@dataclass
class SportControllerStatus:
    allow_hardware_tx: bool = False
    dry_run: bool = False
    backend_name: str = 'none'
    estop_active: bool = False
    was_moving: bool = False
    cmd_timed_out: bool = True
    rx_count: int = 0
    tx_move_count: int = 0
    tx_stop_count: int = 0
    tx_balance_stand_count: int = 0
    tx_damp_count: int = 0
    blocked_tx_count: int = 0
    last_blocked_reason: str = ''
    last_cmd: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    last_api_error: int = 0


class SafetyInterlockedSportController:
    """Enforces allow_hardware_tx interlock, 0.25 s watchdog StopMove, E-stop, and clamping."""

    def __init__(
        self,
        backend: BaseSportBackend,
        allow_hardware_tx: bool = False,
        dry_run: bool = False,
        cmd_timeout_sec: float = 0.25,
        limits: RealVelocityLimits = RealVelocityLimits(),
        estop_damp: bool = False,
    ):
        self.backend = backend
        self.allow_hardware_tx = bool(allow_hardware_tx)
        self.dry_run = bool(dry_run)
        self.cmd_timeout_sec = max(0.02, float(cmd_timeout_sec))
        self.limits = limits
        self.estop_damp = bool(estop_damp)

        self._last_cmd: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._last_cmd_mono: float = -math.inf
        self._estop_active: bool = False
        self._estop_stop_sent: bool = False
        self._was_moving: bool = False
        self._cmd_timed_out: bool = True

        self.rx_count: int = 0
        self.tx_move_count: int = 0
        self.tx_stop_count: int = 0
        self.tx_balance_stand_count: int = 0
        self.tx_damp_count: int = 0
        self.blocked_tx_count: int = 0
        self.last_blocked_reason: str = ''
        self.last_api_error: int = 0

    def assert_tx_allowed(self, action_desc: str = 'SDK2 TX') -> None:
        if not self.allow_hardware_tx:
            self.blocked_tx_count += 1
            self.last_blocked_reason = (
                f'Blocked {action_desc}: allow_hardware_tx is false (safety interlock active).'
            )
            raise HardwareTxBlockedError(self.last_blocked_reason)

    def _record_block(self, action_desc: str) -> None:
        self.blocked_tx_count += 1
        self.last_blocked_reason = (
            f'Blocked {action_desc}: allow_hardware_tx is false (safety interlock active).'
        )

    def on_cmd_vel(self, vx: float, vy: float, wz: float, now_mono: float) -> Tuple[float, float, float]:
        if self._estop_active:
            self._last_cmd = (0.0, 0.0, 0.0)
            return self._last_cmd

        clamped = clamp_real_twist(vx, vy, wz, self.limits)
        self._last_cmd = clamped
        self._last_cmd_mono = float(now_mono)
        self.rx_count += 1
        return clamped

    def on_safety_status(self, estop_active: bool, safe_to_move: bool = True) -> bool:
        """Update E-stop latch from SafetyStatus; returns True if an immediate stop fired."""
        engaged = bool(estop_active) or (not bool(safe_to_move))
        if engaged and not self._estop_active:
            self._estop_active = True
            self._estop_stop_sent = False
            self._last_cmd = (0.0, 0.0, 0.0)
            return self._dispatch_stop_or_damp(force=True, reason='safety_status E-stop')
        if not engaged and self._estop_active:
            self._estop_active = False
            self._estop_stop_sent = False
        return False

    def _dispatch_stop_or_damp(self, force: bool = False, reason: str = 'StopMove') -> bool:
        if self.estop_damp and self._estop_active:
            if not self.allow_hardware_tx:
                self._record_block(f'Damp(1001) [{reason}]')
                self._was_moving = False
                return False
            self.last_api_error = self.backend.damp()
            self.tx_damp_count += 1
            if self.last_api_error != 0:
                return False
            self._was_moving = False
            self._estop_stop_sent = True
            return True

        if force or self._was_moving:
            if not self.allow_hardware_tx:
                self._record_block(f'StopMove(1003) [{reason}]')
                self._was_moving = False
                return False
            self.last_api_error = self.backend.stop_move()
            self.tx_stop_count += 1
            if self.last_api_error != 0:
                return False
            self._was_moving = False
            if self._estop_active:
                self._estop_stop_sent = True
            return True
        return False

    def step(self, now_mono: float) -> Tuple[str, Tuple[float, float, float]]:
        """Run one periodic control step; returns (action_name, active_cmd)."""
        if self._estop_active:
            self._last_cmd = (0.0, 0.0, 0.0)
            self._cmd_timed_out = True
            if not self._estop_stop_sent or self._was_moving:
                sent = self._dispatch_stop_or_damp(force=True, reason='estop_active')
                return ('DAMP' if self.estop_damp else 'STOP') if sent else 'BLOCKED', (0.0, 0.0, 0.0)
            return 'IDLE', (0.0, 0.0, 0.0)

        age = (float(now_mono) - self._last_cmd_mono) if self.rx_count > 0 else math.inf
        timed_out = age > self.cmd_timeout_sec
        self._cmd_timed_out = timed_out

        if timed_out:
            self._last_cmd = (0.0, 0.0, 0.0)
            if self._was_moving:
                sent = self._dispatch_stop_or_damp(force=True, reason='cmd_timeout')
                return ('STOP' if sent else 'BLOCKED'), (0.0, 0.0, 0.0)
            return 'IDLE', (0.0, 0.0, 0.0)

        vx, vy, wz = self._last_cmd
        if vx == 0.0 and vy == 0.0 and wz == 0.0:
            if self._was_moving:
                sent = self._dispatch_stop_or_damp(force=True, reason='zero_cmd')
                return ('STOP' if sent else 'BLOCKED'), (0.0, 0.0, 0.0)
            return 'IDLE', (0.0, 0.0, 0.0)

        if not self.allow_hardware_tx:
            self._record_block(f'Move(1008, vx={vx:.3f}, vy={vy:.3f}, wz={wz:.3f})')
            return 'BLOCKED', (0.0, 0.0, 0.0)

        self.last_api_error = self.backend.move(vx, vy, wz)
        self.tx_move_count += 1
        self._was_moving = True
        return 'MOVE', (vx, vy, wz)

    def trigger_stop_move(self, raise_on_block: bool = False) -> Tuple[bool, str]:
        self._last_cmd = (0.0, 0.0, 0.0)
        if not self.allow_hardware_tx:
            if raise_on_block:
                self.assert_tx_allowed('StopMove(1003)')
            self._record_block('StopMove(1003)')
            return False, self.last_blocked_reason
        self.last_api_error = self.backend.stop_move()
        self.tx_stop_count += 1
        if self.last_api_error != 0:
            return False, f'StopMove(1003) failed (code={self.last_api_error})'
        self._was_moving = False
        return True, f'StopMove(1003) sent (code={self.last_api_error})'

    def trigger_balance_stand(self, raise_on_block: bool = False) -> Tuple[bool, str]:
        if not self.allow_hardware_tx:
            if raise_on_block:
                self.assert_tx_allowed('BalanceStand(1002)')
            self._record_block('BalanceStand(1002)')
            return False, self.last_blocked_reason
        self.last_api_error = self.backend.balance_stand()
        self.tx_balance_stand_count += 1
        return self.last_api_error == 0, f'BalanceStand(1002) sent (code={self.last_api_error})'

    def trigger_damp(self, raise_on_block: bool = False) -> Tuple[bool, str]:
        self._last_cmd = (0.0, 0.0, 0.0)
        if not self.allow_hardware_tx:
            if raise_on_block:
                self.assert_tx_allowed('Damp(1001)')
            self._record_block('Damp(1001)')
            return False, self.last_blocked_reason
        self.last_api_error = self.backend.damp()
        self.tx_damp_count += 1
        if self.last_api_error != 0:
            return False, f'Damp(1001) failed (code={self.last_api_error})'
        self._was_moving = False
        return True, f'Damp(1001) sent (code={self.last_api_error})'

    def status(self) -> SportControllerStatus:
        return SportControllerStatus(
            allow_hardware_tx=self.allow_hardware_tx,
            dry_run=self.dry_run,
            backend_name=self.backend.name,
            estop_active=self._estop_active,
            was_moving=self._was_moving,
            cmd_timed_out=self._cmd_timed_out,
            rx_count=self.rx_count,
            tx_move_count=self.tx_move_count,
            tx_stop_count=self.tx_stop_count,
            tx_balance_stand_count=self.tx_balance_stand_count,
            tx_damp_count=self.tx_damp_count,
            blocked_tx_count=self.blocked_tx_count,
            last_blocked_reason=self.last_blocked_reason,
            last_cmd=self._last_cmd,
            last_api_error=self.last_api_error,
        )
