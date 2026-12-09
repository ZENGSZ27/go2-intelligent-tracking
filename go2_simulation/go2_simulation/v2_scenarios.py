"""Actor choreography only; these poses are NOT acceptance ground truth."""
from dataclasses import dataclass
from typing import Dict, Tuple

SCENARIOS = ('crossing_open', 'blocked_corridor', 'occluded_identity')
CONTACT_MODELS = ('target_person', 'distractor_person', 'gate', 'occlusion_panel',
                  'wall_north', 'wall_south', 'wall_east', 'wall_west')


@dataclass(frozen=True)
class Anchor:
    x: float
    y: float


@dataclass(frozen=True)
class SceneFrame:
    phase: str
    poses: Dict[str, Tuple[float, float, float]]


def scene_at(scenario: str, seconds: float, anchor: Anchor, started: bool = True) -> SceneFrame:
    t = max(0., seconds)
    poses = {'target_person': (2.6, .45, 0.),
             'distractor_person': (3., -1.2, 0.),
             'gate': (4., 0., 3.), 'occlusion_panel': (anchor.x, anchor.y, 3.)}
    if scenario == 'crossing_open':
        poses['target_person'] = (2.6 + .16 * t, .45, 0.)
        if t < 5.:
            phase, y = 'following', -1.2
        elif t < 9.8:
            phase, y = 'crossing_enter', -1.2 + .25 * (t - 5.)
        elif t < 23.:
            phase, y = 'crossing_hold', 0.
        else:
            phase, y = 'following_after_crossing', min(1.2, .25 * (t - 23.))
        poses['distractor_person'] = (anchor.x, y, 0.)
    elif scenario == 'blocked_corridor':
        poses['target_person'] = (5. + .04 * min(t, 25.) + .16 * max(0., t - 25.), .45, 0.)
        poses['distractor_person'] = (-1.2, -1.2, 0.)
        poses['gate'] = (4., 0., .15 if started and t < 25. else 3.)
        phase = 'gate_closed' if t < 25. else 'gate_clear'
    elif scenario == 'occluded_identity':
        poses['target_person'] = (2.6 + .1 * min(t, 8.) + .1 * min(12., max(0., t - 13.)), .45, 0.)
        short, long = 8. <= t < 10.5, 25. <= t < 37.
        poses['occlusion_panel'] = (anchor.x, anchor.y, .95 if short or long else 3.)
        # Keep the passer-by farther down the same lane for the short event:
        # the former start put most of the person outside the camera view.
        # Rejoin the original long-event path smoothly, without a lateral jump.
        u = min(1., max(0., (t - 10.5) / (25. - 10.5)))
        early_lead = 1.1 * (1. - u * u * (3. - 2. * u))
        poses['distractor_person'] = (2.3 + .15 * max(0., t - 6.) + early_lead, -1.05, 0.)
        phase = ('short_occlusion' if short else 'long_occlusion' if long else
                 'manual_lock_required' if t >= 37. else
                 'short_recovery' if t >= 10.5 else 'following')
    else:
        raise ValueError(f'Unknown V2 scenario: {scenario}')
    return SceneFrame(phase, poses)
