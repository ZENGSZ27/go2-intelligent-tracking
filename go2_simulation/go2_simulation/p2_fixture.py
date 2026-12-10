"""Deterministic board poses in the P2 Gazebo room, never an input to control."""
from dataclasses import dataclass
import math

SCENARIOS = ('static', 'straight', 'curve', 'stop_and_go', 'loss_short', 'loss_long')
BOARD_X, BOARD_Z = 2.6, 0.80
HIDE_START = 8.0
HIDE_LENGTH = {'loss_short': 1.0, 'loss_long': 10.0}
MAX_TRAVEL = 16.0  # finite room; hold the end pose instead of crossing a wall


@dataclass(frozen=True)
class Frame:
    x: float
    y: float
    z: float
    phase: str
    yaw: float = 0.0


def board_frame(scenario: str, elapsed_s: float, speed_mps: float = 0.15) -> Frame:
    if scenario not in SCENARIOS:
        raise ValueError('unknown P2 scenario: ' + scenario)
    if not math.isfinite(elapsed_s) or elapsed_s < 0:
        raise ValueError('invalid fixture elapsed time')
    if not math.isfinite(speed_mps) or not 0.0 < speed_mps <= 0.30:
        raise ValueError('P2 fixture speed must be in (0, 0.30] m/s')
    if scenario == 'static':
        return Frame(BOARD_X, 0.0, BOARD_Z, 'static')
    t = elapsed_s
    phase = 'moving'
    hidden = False
    if scenario == 'stop_and_go':
        cycle, local = divmod(t, 7.0)
        t = 4.0 * cycle + min(local, 4.0)
        phase = 'dwell' if local >= 4.0 else 'moving'
    elif scenario in HIDE_LENGTH:
        dt = HIDE_LENGTH[scenario]
        hidden = HIDE_START <= t < HIDE_START + dt
        # Lift exhibit above camera FOV, pause longitudinal movement, re-present
        # the exact same Gazebo model. This is a disappearance, not an occluder.
        t -= min(max(0.0, t - HIDE_START), dt)
        phase = 'removed' if hidden else ('returned' if elapsed_s >= HIDE_START + dt else 'moving')
    travel = min(t * speed_mps, MAX_TRAVEL)
    # The board does NOT face the robot using ground truth. Its fixed world yaw
    # makes oblique views during turns a legitimate monocular error source.
    y = 0.65 * math.sin(travel / 1.7) if scenario == 'curve' else 0.0
    if travel >= MAX_TRAVEL:
        phase = 'end_hold'
    return Frame(BOARD_X + travel, y, 30.0 if hidden else BOARD_Z, phase)

def fixture_frame(kind: str, scenario: str, elapsed_s: float, speed_mps: float = 0.15) -> Frame:
    """Actual V1 person trajectories for normal trials; removal events control visibility only."""
    base = board_frame(scenario, elapsed_s, speed_mps)  # shared parameter checks/event phases
    if kind == 'board':
        return base
    if kind != 'person':
        raise ValueError('target_kind must be person or board')
    from go2_simulation.trajectories import compute_target_pose

    if scenario in HIDE_LENGTH:
        base_time = elapsed_s - min(max(0.0, elapsed_s - HIDE_START), HIDE_LENGTH[scenario])
        mode = 'straight'
    else:
        base_time, mode = elapsed_s, scenario
    x, y, _z, vx, vy, yaw = compute_target_pose(mode, base_time, speed_mps)
    phase = base.phase if scenario in HIDE_LENGTH else (
        'static' if scenario == 'static' else ('moving' if math.hypot(vx, vy) > 1e-6 else 'dwell'))
    return Frame(x, y, 30.0 if phase == 'removed' else 0.0, phase, yaw)
