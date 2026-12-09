"""Scenario choreography is separate from both perception and navigation."""
import importlib
import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path


def api():
    assert importlib.util.find_spec('go2_simulation.v2_scenarios') is not None, 'V2 scene controller missing'
    return importlib.import_module('go2_simulation.v2_scenarios')


def test_open_crossing_really_blocks_then_leaves_a_side_passage():
    s = api()
    anchor = s.Anchor(3., 0.)
    held = s.scene_at('crossing_open', 14., anchor)
    assert held.phase == 'crossing_hold'
    assert held.poses['distractor_person'] == (3., 0., 0.)
    assert held.poses['target_person'][0] > 4.
    assert s.scene_at('crossing_open', 32., anchor).poses['distractor_person'][1] >= 1.19


def test_closed_gate_has_original_on_far_side_and_cannot_be_driven_through():
    s = api()
    for t in (0., 5., 20., 24.9):
        frame = s.scene_at('blocked_corridor', t, s.Anchor(0., 0.))
        assert frame.poses['target_person'][0] > 4.5
        assert frame.poses['gate'][2] == .15
    assert s.scene_at('blocked_corridor', 25., s.Anchor(0., 0.)).poses['gate'][2] == 3.


def test_gate_stays_open_until_original_is_manually_locked_and_window_starts():
    s = api()
    assert s.scene_at('blocked_corridor', 0., s.Anchor(0., 0.), started=False).poses['gate'][2] == 3.


def test_occlusion_pedestrian_has_continuous_motion_independent_of_panel_reanchoring():
    s = api()
    before = s.scene_at('occluded_identity', 24.99, s.Anchor(2., 0.))
    after = s.scene_at('occluded_identity', 25.01, s.Anchor(4., .3))
    a, b = before.poses['distractor_person'], after.poses['distractor_person']
    assert abs(b[0]-a[0]) < .01 and b[1] == a[1] == -1.05
    assert b[0] > a[0]


def test_occlusion_passer_stays_in_lane_and_rejoins_original_long_path():
    s = api()
    def pedestrian(t):
        return s.scene_at('occluded_identity', t, s.Anchor(2.88, .37)).poses['distractor_person']
    previous = pedestrian(0.)[0]
    for i in range(1, 3751):
        t = i / 100.
        x, y, z = pedestrian(t)
        assert y == -1.05 and z == 0.
        assert -1.e-9 <= x - previous <= .0015 + 1.e-9
        if t >= 25.:
            assert abs(x - (2.3 + .15 * (t - 6.))) < 1.e-9
        previous = x


def test_short_occlusion_passer_inside_horizontal_camera_frustum_for_recorded_poses():
    import math
    from ament_index_python.packages import get_package_share_directory
    from go2_tests.v2_urdf import camera_bearing, installed_model
    path = Path(get_package_share_directory('go2_description')) / 'urdf/go2_edu.urdf.xacro'
    camera, _ = installed_model(path)
    half_fov = float(ET.parse(path).getroot().findtext('.//sensor[@name="front_rgb_camera"]/camera/horizontal_fov')) / 2.
    for t, rx, ry, yaw in [(8., 1.48, .16, .13), (9., 1.52, .16, .13), (10.5, 1.53, .17, .25)]:
        actor = api().scene_at('occluded_identity', t, api().Anchor(2.88, .37)).poses['distractor_person']
        # Offline fixture plausibility only: project the edges, not just the
        # center; actual detections during occlusion remain an acceptance gate.
        for dy in (-.35, .35):
            bearing = camera_bearing([rx, ry, yaw, .24], [actor[0], actor[1] + dy, 0., actor[2]], camera)
            assert abs(bearing) < half_fov - math.radians(2.)


def test_short_occlusion_is_below_window_and_long_occlusion_is_terminal():
    s = api()
    anchor = s.Anchor(2., .2)
    assert s.scene_at('occluded_identity', 8., anchor).phase == 'short_occlusion'
    assert s.scene_at('occluded_identity', 10.49, anchor).poses['occlusion_panel'][2] == .95
    assert s.scene_at('occluded_identity', 10.5, anchor).poses['occlusion_panel'][2] == 3.
    assert s.scene_at('occluded_identity', 25., anchor).phase == 'long_occlusion'
    assert s.scene_at('occluded_identity', 31., anchor).poses['occlusion_panel'][2] == .95
    assert s.scene_at('occluded_identity', 37., anchor).phase == 'manual_lock_required'


def test_scene_world_has_independent_contacts_on_every_relevant_collision():
    root = Path(__file__).resolve().parents[2]
    path = root / 'go2_simulation/worlds/tracking_v2_demo.world'
    assert path.is_file(), 'Dedicated real Gazebo world missing'
    world = ET.parse(path).getroot().find('world')
    assert world.find("plugin[@filename='libgazebo_ros_state.so']") is not None
    names = {'target_person', 'distractor_person', 'gate', 'occlusion_panel',
             'wall_north', 'wall_south', 'wall_east', 'wall_west'}
    for name in names:
        model = world.find(f"model[@name='{name}']")
        assert model is not None
        collision = model.find('link/collision')
        sensor = model.find('link/sensor')
        assert sensor.get('type') == 'contact'
        assert sensor.findtext('contact/collision') == collision.get('name')
        assert sensor.find("plugin[@filename='libgazebo_ros_bumper.so']") is not None


def test_installed_kinematic_urdf_fits_the_declared_body_and_camera_metrics():
    import math
    from ament_index_python.packages import get_package_share_directory
    from go2_tests.v2_urdf import installed_model, camera_bearing
    camera, bounds = installed_model(Path(get_package_share_directory('go2_description')) / 'urdf/go2_edu.urdf.xacro')
    assert bounds['collision_count'] >= 12
    assert .25 < bounds['max_xyz'][0] <= .50
    assert .10 < bounds['max_xyz'][1] <= .30
    bearing = camera_bearing([0., 0., 0., .3], [3., .5, 0., 0.], camera)
    assert 0. < bearing < math.pi/4
