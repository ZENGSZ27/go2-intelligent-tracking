"""Pure P2 monocular follower (V1 person IDs or an optional unique board). Distances metres, positive yaw left; steady seconds."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Config:
    follow_distance_m: float = 1.5
    min_distance_m: float = .75
    max_linear_mps: float = .32
    max_angular_rps: float = .48
    search_rate_rps: float = .06
    search_timeout_sec: float = 15.
    stop_dwell_sec: float = .25
    distance_deadband_m: float = .08
    angle_deadband_rad: float = .035
    confirmation_frames: int = 3

    def __post_init__(self):
        values = vars(self).values()
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('all P2 limits must be positive and finite')
        if not (self.min_distance_m + self.distance_deadband_m < self.follow_distance_m
                and self.search_rate_rps <= self.max_angular_rps
                and self.stop_dwell_sec < self.search_timeout_sec
                and self.confirmation_frames == int(self.confirmation_frames)
                and self.confirmation_frames >= 2):
            raise ValueError('inconsistent P2 limits')


@dataclass(frozen=True)
class Command:
    state: str
    reason: str
    target_id: int = -1
    linear_mps: float = 0.
    angular_rps: float = 0.


class Follower:
    def __init__(self, config=None):
        self.cfg = config or Config()
        self.enabled = self.running = False
        self.reason = 'disabled'
        self.stamps = {}              # source stamps, in ROS time
        self.received = {}            # local monotonic receipt of new frames only
        self.generation = None
        self.safety_ok = False
        self.safety_reason = 'no_safety'
        self.clearance = -1.
        self.v_actual = self.w_actual = 0.
        self.last_bearing = 0.
        self.identity = -1
        self.obs = None
        self.frames = 0
        self.candidate = -1
        self.confirmed = False
        self.loss_start = self.arm_time = 0.
        self.missing = False
        self.last_ros = None
        self.outward_frames = 0
        self.radial_mps = 0.

    def disable(self, reason):
        self.enabled = self.running = self.confirmed = self.missing = False
        self.reason = reason
        self.frames = 0
        self.candidate = self.identity = -1
        self.obs = None
        self.outward_frames = 0
        self.radial_mps = 0.

    def arm(self, now):
        if self.enabled:
            return
        self.disable('waiting_for_fresh_inputs')
        self.arm_time = now
        self.enabled = True
        self.last_bearing = 0.

    def accept_stamp(self, key, stamp, ros, now, max_age):
        if (not all(math.isfinite(v) for v in (stamp, ros, now))
                or stamp <= 0 or not -.02 <= ros - stamp <= max_age
                or stamp <= self.stamps.get(key, -math.inf)):
            return False
        self.stamps[key] = stamp
        self.received[key] = now
        return True

    def vision(self, stamp, ros, now, ident, distance, bearing, tracked, vx=0., vy=0.):
        if not self.accept_stamp('camera', stamp, ros, now, .35):
            return False
        valid = (tracked and ident > 0 and (self.identity < 0 or self.identity == ident)
                 and math.isfinite(distance) and distance > 0
                 and math.isfinite(bearing) and abs(bearing) < math.pi / 2)
        if not self.enabled:
            return True
        if not valid:
            if self.confirmed:
                self.loss_start = now
                self.missing = True
            self.confirmed = False
            self.frames = 0
            self.candidate = -1
            self.obs = None
            self.outward_frames = 0
            self.radial_mps = 0.
            return True
        if self.candidate != ident:
            self.frames = 0
            self.outward_frames = 0
            self.candidate = ident
        radial = vx*math.cos(bearing) + vy*math.sin(bearing)
        self.radial_mps = radial if math.isfinite(radial) and .06 <= radial <= .45 else 0.
        self.outward_frames = min(3, self.outward_frames + 1) if self.radial_mps > 0 else 0
        self.frames += 1
        self.obs = (ident, distance, bearing)
        return True

    def odom(self, stamp, ros, now, v, w):
        if math.isfinite(v) and math.isfinite(w) and self.accept_stamp('odom', stamp, ros, now, .4):
            self.v_actual, self.w_actual = v, w

    def scan(self, stamp, ros, now, clearance):
        if self.accept_stamp('scan', stamp, ros, now, .5):
            self.clearance = clearance if math.isfinite(clearance) else -1.

    def safety(self, stamp, ros, now, generation, estop, safe, risk, cmd_timeout, sensor_timeout, reason):
        if not self.accept_stamp('safety', stamp, ros, now, .3):
            return
        if estop or (self.generation is not None and generation != self.generation):
            self.disable('estop_or_generation_changed')
        self.generation = generation
        self.safety_ok = bool(safe and not estop and not cmd_timeout and not sensor_timeout
                              and risk < 2 and (reason in ('OK', 'FUSION_FALLBACK')
                                               or reason.startswith('SLOWDOWN(')))
        self.safety_reason = reason

    def step(self, now, ros):
        c = self.cfg
        if self.last_ros is not None and ros < self.last_ros - .001:
            self.disable('clock_reset')
            self.stamps.clear()
            self.received.clear()
        self.last_ros = ros
        if not self.enabled:
            return Command('STOPPED', self.reason)
        failure = ''
        for key, limit in (('camera', .35), ('odom', .4), ('scan', .5), ('safety', .3)):
            if (not 0 <= now - self.received.get(key, -math.inf) <= limit
                    or not -.02 <= ros - self.stamps.get(key, -math.inf) <= limit):
                failure = 'stale_' + key
                break
        if not failure and not self.safety_ok:
            failure = 'safety:' + self.safety_reason
        if not failure and not self.clearance >= .55:
            failure = 'obstacle_or_invalid_scan'
        if failure:
            if self.running or now - self.arm_time > 20.:
                self.disable(failure)
                return Command('STOPPED', failure)
            return Command('ARMING', failure)
        if not self.running:
            self.running = True
            self.loss_start = now
            self.missing = True
        if self.missing and now - self.loss_start >= c.search_timeout_sec:
            self.disable('search_timeout')
            return Command('STOPPED', self.reason)
        if self.obs is None:
            if now - self.loss_start < c.stop_dwell_sec:
                return Command('LOST' if self.identity > 0 else 'SEARCH', 'stationary_dwell', self.identity)
            if abs(self.v_actual) > .05:
                return Command('LOST', 'wait_until_still', self.identity)
            return Command('SEARCH', 'bounded_rotation', self.identity, 0.,
                           math.copysign(c.search_rate_rps, self.last_bearing or 1.))
        ident, distance, bearing = self.obs
        if distance <= c.min_distance_m:
            self.disable('visual_min_distance')
            return Command('STOPPED', self.reason)
        if self.frames < c.confirmation_frames:
            return Command('CAPTURE', 'confirm_distinct_frames', self.identity)
        self.identity = ident
        self.confirmed, self.missing = True, False
        self.last_bearing = bearing
        # A proportional distance loop with mild odometry speed feedback. Never reverse.
        err = distance - c.follow_distance_m
        if abs(bearing) > .45 or err < 0:
            v = 0.
        else:
            # Start gently when the same fresh fused target is already walking away.
            # Monocular input has no target velocity and retains its original hold.
            advance = (min(.12, .65 * self.radial_mps)
                       if self.outward_frames >= 3 and abs(bearing) <= .25 else 0.)
            correction = .75 * err if err > c.distance_deadband_m else 0.
            desired = min(c.max_linear_mps, correction + advance) * math.cos(bearing)
            v = (max(0., min(c.max_linear_mps, desired + .15 * (desired - self.v_actual)))
                 if desired > 0. else 0.)
        w = 0. if abs(bearing) <= c.angle_deadband_rad else max(
            -c.max_angular_rps, min(c.max_angular_rps, 1.3 * bearing))
        return Command('FOLLOW', 'visible', ident, v, w)


def scan_clearance(ranges, range_min, range_max, angle_increment):
    """Treat positive infinity as no return; unknown, partial, or corrupt scans fail closed."""
    if (not all(math.isfinite(x) for x in (range_min, range_max, angle_increment))
            or not 0 <= range_min < range_max or len(ranges) < 32
            or abs(angle_increment) * len(ranges) < math.radians(350)):
        return -1.
    result = range_max
    for r in ranges:
        if r == math.inf:
            continue
        if not math.isfinite(r) or not range_min <= r <= range_max:
            return -1.
        result = min(result, r)
    return result

class ScanEvidence:
    """Record both clocks. A scan ahead of /clock cannot provide clearance until it catches up."""
    def __init__(self):
        self.callbacks = self.accepted = self.dropped = self.deferred = 0
        self.last_arrival = self.last_stamp = None
        self.last_result = 'never_received'
        self.pending = []

    def observe(self, follower, stamp, ros, now, clearance):
        self.callbacks += 1
        self.last_arrival, self.last_stamp = now, stamp
        self.flush(follower, ros, now)
        if not math.isfinite(stamp) or stamp <= 0.:
            self.dropped += 1
            self.last_result = 'invalid_stamp'
        elif 0. < stamp - ros <= .12:
            # Bounded queue, no extrapolation. Arrival time is never replaced by flush time.
            if len(self.pending) >= 4:
                self.pending.pop(0)
                self.dropped += 1
            self.pending.append((stamp, now, clearance))
            self.deferred += 1
            self.last_result = 'waiting_for_clock'
        elif stamp > ros:
            self.dropped += 1
            self.last_result = 'future_stamp'
        else:
            self.accept(follower, stamp, ros, now, clearance)

    def accept(self, follower, stamp, ros, arrival, clearance):
        if stamp <= follower.stamps.get('scan', -math.inf):
            self.dropped += 1
            self.last_result = 'duplicate_or_out_of_order'
        elif ros - stamp > .5:
            self.dropped += 1
            self.last_result = 'old_source_stamp'
        else:
            follower.scan(stamp, ros, arrival, clearance)
            self.accepted += 1
            self.last_result = 'accepted' if clearance >= 0 else 'invalid_scan'

    def flush(self, follower, ros, now):
        remain = []
        for stamp, arrival, clearance in self.pending:
            if now - arrival > .12 or ros + .12 < stamp:
                self.dropped += 1
                self.last_result = 'clock_wait_expired'
            elif ros >= stamp:
                self.accept(follower, stamp, ros, arrival, clearance)
            else:
                remain.append((stamp, arrival, clearance))
        self.pending = remain

    def report(self, follower, ros, now):
        def age(t, clock):
            return round((clock - t) * 1000, 1) if t is not None and math.isfinite(t) else None
        return dict(rx=self.callbacks, accepted=self.accepted, dropped=self.dropped,
                    deferred=self.deferred, result=self.last_result,
                    last_rx_age_ms=age(self.last_arrival, now), last_source_age_ms=age(self.last_stamp, ros),
                    accepted_rx_age_ms=age(follower.received.get('scan'), now),
                    accepted_source_age_ms=age(follower.stamps.get('scan'), ros),
                    clearance_m=round(follower.clearance, 3))
