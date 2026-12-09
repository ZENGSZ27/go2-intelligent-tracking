"""Full pipeline: real original continuity plus conservative, independent depth vetoes."""
import numpy as np

from go2_perception.bytetrack import TrackedDetection
from go2_perception.identity_motion_guard import CameraPose2, MotionLimits, RayObservation
from go2_perception.tracker_backend import PerceptionConfig, PerceptionPipeline


class Backend:
    backend_name = 'mock'
    boxes = []
    def detect_and_track(self, image):
        return self.boxes


class Frame:
    limits = MotionLimits(1., 3., .02, .02, .01, 1., 1., .5)
    lidar_corroboration_enabled = True

    def __init__(self, t, depth=2., cloud=None, ego=0., yaw=0., mono_angle=0.):
        self.mono_angle=mono_angle
        self.now_ns = self.stamp_ns = round(t*1e9)
        self.lidar_stamp_ns = self.stamp_ns if cloud is None else round(cloud*1e9)
        self.depth, self.ego, self.yaw = depth, ego, yaw

    def ray(self, bounds):
        return RayObservation(self.stamp_ns, CameraPose2(self.ego,0.,self.yaw,self.stamp_ns),
                              -self.yaw, bounds)

    def observation_for_bbox(self, bbox, bearing):
        r = self.ray((1.,4.))
        return RayObservation(r.stamp_ns,r.pose,r.bearing_rad+self.mono_angle,r.range_bounds_m)

    def lidar_observation_for_bbox(self, bbox, bearing):
        if self.depth is None:
            return None
        return self.ray((self.depth-.15,self.depth+.15))


def runner():
    cfg = PerceptionConfig(backend='mock',warmup_on_start=False)
    cfg.reid.strict_locked_identity = True
    p = PerceptionPipeline(cfg, backend=Backend())
    p.reid_extractor.extract = lambda image, bbox: np.array([1.,0.],dtype=np.float32)
    def run(t, raw=7, lock=7, peer=False, **kw):
        p.backend.boxes = [] if raw is None else [
            TrackedDetection(raw,0,'person',.95,(30.,10.,70.,85.))]
        if peer:
            p.backend.boxes.append(TrackedDetection(8,0,'person',.95,(70.,10.,95.,85.)))
        out = p.process_frame(np.zeros((100,100,3),dtype=np.uint8),t,
                              locked_target_id=lock,motion_context=Frame(t,**kw))
        return [r.target_id for r in out]
    return run


def ready(run, depth=2.):
    assert run(1.,lock=None) == [7]
    assert run(1.1,depth=depth) == [7]
    assert run(1.2,depth=depth) == [7]
    assert run(1.3,raw=None) == []
    assert run(1.4,raw=None) == []


def test_actual_original_reclaims_only_after_two_distinct_depth_exposures_with_ego_motion():
    run=runner(); ready(run)
    assert run(1.6,9,depth=1.7,ego=.3,yaw=.2) != [7]
    assert run(1.7,9,depth=1.7,ego=.3,yaw=.2,cloud=1.6) != [7]
    assert run(1.8,9,depth=1.7,ego=.3,yaw=.2) == [7]


def test_same_bearing_high_appearance_different_depth_does_not_walk_anchor_away():
    run=runner(); ready(run)
    for t in (1.6,1.7,1.8,2.,2.2):
        assert run(t,9,depth=3.) != [7]
    assert run(2.3,8,depth=2.) != [7]
    assert run(2.4,8,depth=2.) == [7]


def test_gap_without_independent_pregap_or_postgap_evidence_abstains():
    run=runner(); ready(run,depth=None)
    assert run(1.5,8) != [7] and run(1.6,8) != [7]
    run=runner(); ready(run)
    assert run(1.5,8,depth=None) != [7] and run(1.6,8,depth=None) != [7]
    assert run(1.7,8) != [7] and run(1.8,8) == [7]


def test_lone_missed_frame_does_not_require_reacquisition_timeout_stays_closed():
    run=runner()
    assert run(1.,lock=None) == [7] and run(1.1) == [7]
    assert run(1.2,raw=None) == [] and run(1.3) == [7]
    assert run(1.4,raw=None) == [] and run(1.5,raw=None) == []
    assert run(4.4,8) != [7] and run(4.5,8) != [7]

def test_two_50ms_appearance_misses_do_not_create_a_geometry_reacquisition():
    run = runner()
    assert run(1.,lock=None) == [7] and run(1.05,depth=None) == [7]
    # Equal appearance scores on two real boxes cause a strict ranking veto.
    for t in (1.10,1.15):
        ids = run(t,peer=True,depth=None)
        assert len(ids) == 2 and 7 not in ids
    assert run(1.20,depth=None) == [7]  # normal appearance / geometry gates remain in force
    # No independent anchor or post-gap measurement exists: a sustained loss still abstains.
    assert run(1.25,raw=None) == [] and run(1.30,raw=None) == []
    assert run(1.45,raw=None) == []
    assert run(1.50,depth=None) != [7]

def test_shadow_exposes_both_residuals_even_for_vetoed_tracks_without_changing_decision():
    from go2_perception.reacquisition_corridor import ReacquisitionCorridor
    c = ReacquisitionCorridor(Frame.limits)
    for t in (1.,1.05):
        f=Frame(t)
        assert c.gate(f.stamp_ns,f.now_ns,f.lidar_stamp_ns,[7],[f.ray((1.9,2.1))],[True]) == [True]
        c.finish(f.stamp_ns,f.now_ns,f.lidar_stamp_ns,True,f.ray((1.9,2.1)))
    f=Frame(1.8)
    mask=c.gate(f.stamp_ns,f.now_ns,f.lidar_stamp_ns,[8,9],
                [f.ray((1.9,2.1)), f.ray((3.,3.2))], [False,False],
                visual=[("compatible",True),("incompatible",True)])
    assert mask == [False,False] and c.pending is None
    assert c.shadow_counts == {"inside/compatible/quarantined":1,"outside/incompatible/quarantined":1}
    assert [(r["raw"],r["residual_m"]) for r in c.shadow_last] == [(8,(0.,0.)),(9,(1.1,1.1))]
    assert "last_candidate_frame=1800000000" in c.diagnostics()

def _quarantined(run):
    assert run(1.,lock=None) == [7]
    assert run(1.05) == [7] and run(1.1) == [7]
    # An actually observed incompatible generation with this raw ID.
    assert run(1.15,9,mono_angle=2.) != [7]


def test_reused_raw_epoch_restores_original_only_after_absent_images_and_two_new_scans():
    run=runner(); _quarantined(run)
    for i in range(12,19):
        assert run(i/10,raw=None) == []
    assert run(1.9,9,depth=None) != [7]
    assert run(2.,9) != [7]
    assert run(2.05,9,cloud=2.) != [7]
    assert run(2.1,9) == [7]
    assert run(2.15,9) == [7]


def test_continuously_visible_quarantined_raw_or_missing_camera_time_never_creates_epoch():
    run=runner(); _quarantined(run)
    for i in range(12,24):
        assert run(i/10,9) != [7]
    run=runner(); _quarantined(run)
    assert run(1.25,raw=None) == []
    for t in (2.,2.1,2.2):
        assert run(t,9) != [7]


def test_duplicate_images_cannot_supply_the_missing_negative_exposure_window():
    run=runner(); _quarantined(run)
    for _ in range(7):
        assert run(1.20,raw=None) == []
    assert run(1.8,9) != [7] and run(1.9,9) != [7]

def test_chained_gaps_use_only_verified_depth_pair_and_need_two_new_votes_each_time():
    run=runner(); ready(run)
    assert run(1.6,9) != [7]
    assert run(1.7,9) == [7]
    # Exactly one confirmed image (the restoration itself) separates two gaps.
    for t in (1.75,1.85,1.95,2.05):
        assert run(t,raw=None) == []
    assert run(2.10,12,depth=3.) != [7] and run(2.15,12,depth=3.) != [7]
    assert run(2.2,10) != [7]
    assert run(2.25,10,cloud=2.2) != [7]
    assert run(2.3,10) == [7]


def test_final_gallery_veto_cannot_commit_either_staged_support_point():
    from go2_perception.reacquisition_corridor import ReacquisitionCorridor
    c=ReacquisitionCorridor(Frame.limits)
    for t in (1.,1.1):
        f=Frame(t)
        assert c.gate(f.stamp_ns,f.now_ns,f.lidar_stamp_ns,[7],[f.ray((1.9,2.1))],[True]) == [True]
        c.finish(f.stamp_ns,f.now_ns,f.lidar_stamp_ns,True,f.ray((1.9,2.1)))
    anchors=list(c.history)
    for t,expected in ((1.7,False),(1.8,True)):
        f=Frame(t)
        r=f.ray((2.,2.2))
        assert c.gate(f.stamp_ns,f.now_ns,f.lidar_stamp_ns,[9],[r],[True]) == [expected]
        assert c.history == anchors
        c.finish(f.stamp_ns,f.now_ns,f.lidar_stamp_ns,False,None)
        assert c.history == anchors and c.gap
