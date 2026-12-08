"""Pydantic request/response schemas and ROS 2 interface constant mappings."""

from __future__ import annotations

from typing import Any, Dict, List, Optional
from pydantic import BaseModel, Field, field_validator


BEHAVIOR_STATE_NAMES: Dict[int, str] = {
    0: 'IDLE',
    1: 'TRACKING',
    2: 'OCCLUDED_PREDICT',
    3: 'SEARCHING',
    4: 'PAUSED',
    5: 'ESTOP',
    6: 'FAULT',
}

TRACKING_STATUS_NAMES: Dict[int, str] = {
    0: 'NONE',
    1: 'TRACKING',
    2: 'OCCLUDED',
    3: 'LOST',
}

GESTURE_CODE_NAMES: Dict[int, str] = {
    0: 'NONE',
    1: 'START_RESUME',
    2: 'PAUSE',
    3: 'STOP',
    4: 'POINT_SELECT',
}

RISK_LEVEL_NAMES: Dict[int, str] = {
    0: 'NORMAL',
    1: 'SLOWDOWN',
    2: 'STOP',
    3: 'ESTOP',
}

VALID_TRACKING_COMMANDS = {'start', 'pause', 'resume', 'stop', 'search', 'reset'}


class TrackingModeRequest(BaseModel):
    """Request body for POST /api/tracking/mode."""

    command: str = Field(..., description='Tracking mode command: start|pause|resume|stop|search|reset')

    @field_validator('command')
    @classmethod
    def validate_command(cls, value: str) -> str:
        normalized = value.strip().lower()
        if normalized not in VALID_TRACKING_COMMANDS:
            allowed = ', '.join(sorted(VALID_TRACKING_COMMANDS))
            raise ValueError(f"Unsupported tracking command '{value}'. Allowed: {allowed}")
        return normalized


class TargetLockRequest(BaseModel):
    """Request body for POST /api/tracking/lock."""

    lock: bool = Field(True, description='True to lock onto target, False to unlock')
    target_id: int = Field(-1, description='Track ID to lock (-1 to resolve by class/point)')
    target_class: str = Field('person', description='Preferred target class name')
    norm_x: float = Field(-1.0, description='Normalized image X coordinate [0..1] or -1 if unused')
    norm_y: float = Field(-1.0, description='Normalized image Y coordinate [0..1] or -1 if unused')

    @field_validator('norm_x', 'norm_y')
    @classmethod
    def validate_norm_coord(cls, value: float) -> float:
        if value < -1.0 or value > 1.0:
            raise ValueError('Normalized coordinate must be in [0, 1] or -1.0 when unset')
        return float(value)


class SafetyEstopRequest(BaseModel):
    """Request body for POST /api/safety/estop."""

    engage: bool = Field(..., description='True to engage auxiliary E-stop, False to release')
    reason: str = Field('Dashboard auxiliary E-stop', max_length=256)

    @field_validator('reason')
    @classmethod
    def validate_reason(cls, value: str) -> str:
        cleaned = value.strip()
        return cleaned or 'Dashboard auxiliary E-stop'


class ServiceActionResponse(BaseModel):
    """Uniform response returned by REST control/safety action endpoints."""

    success: bool
    message: str
    locked_target_id: Optional[int] = None
    current_state: Optional[int] = None
    state_name: Optional[str] = None
    estop_active: Optional[bool] = None
    mode: str = 'ros2'


class HealthResponse(BaseModel):
    """Health check response for GET /api/health."""

    status: str
    mode: str
    system_mode: str
    connected: bool
    ros_connected: bool
    mock_mode: bool
    uptime_sec: float
    ws_clients: int
    version: str = '0.1.0'


class SystemMetricsPayload(BaseModel):
    """JSON mirror of go2_interfaces/msg/SystemMetrics."""

    visual_fps: float = 0.0
    control_hz: float = 0.0
    pipeline_latency_ms: float = 0.0
    distance_error_m: float = 0.0
    cmd_vx: float = 0.0
    cmd_vy: float = 0.0
    cmd_wz: float = 0.0
    actual_vx: float = 0.0
    actual_vy: float = 0.0
    actual_wz: float = 0.0


class TelemetrySnapshot(BaseModel):
    """Full dashboard snapshot emitted on GET /api/state and WS /ws/telemetry."""

    timestamp: float
    mode: str
    system_mode: str
    connection_status: str
    ros_connected: bool
    image_size: Dict[str, int]
    metrics: SystemMetricsPayload
    target: Dict[str, Any]
    detections: Dict[str, Any]
    gesture: Dict[str, Any]
    behavior_state: Dict[str, Any]
    safety_status: Dict[str, Any]
    odom: Dict[str, float]
    scan: Dict[str, Any]
    trail: List[List[float]]
    velocity_history: List[Dict[str, float]]
    logs: List[Dict[str, Any]]
