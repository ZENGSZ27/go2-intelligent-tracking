"""Pure tests for the exhibit fixture; no ROS/Gazebo install needed."""
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree as ET

from go2_simulation.p2_fixture import BOARD_X, BOARD_Z, SCENARIOS, board_frame, fixture_frame


ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / 'worlds' / 'p2_exhibit.world'
spec = importlib.util.spec_from_file_location('lighting', ROOT / 'scripts' / 'p2_lighting_world.py')
lighting = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lighting)


class TestP2Fixture(unittest.TestCase):
    def test_all_scenarios_share_initial_and_finite_end(self):
        for name in SCENARIOS:
            first = board_frame(name, 0)
            self.assertEqual((first.x, first.y, first.z), (BOARD_X, 0.0, BOARD_Z))
            last = board_frame(name, 1000, 0.30)
            self.assertLess(last.x + 0.02, 23.95)
            self.assertLess(abs(last.y) + 0.25, 3.95)

    def test_curve_exercises_lateral_control(self):
        self.assertGreater(board_frame('curve', 14).y, 0.4)
        self.assertLess(board_frame('curve', 50).y, -0.4)

    def test_stop_and_go_is_continuous_with_real_dwell(self):
        self.assertEqual(board_frame('stop_and_go', 4).x, board_frame('stop_and_go', 6.99).x)
        self.assertEqual(board_frame('stop_and_go', 6.99).phase, 'dwell')
        self.assertGreater(board_frame('stop_and_go', 8).x, board_frame('stop_and_go', 7).x)

    def test_removed_pose_and_return_no_horizontal_jump(self):
        for scene, duration in [('loss_short', 1.0), ('loss_long', 10.0)]:
            before, event, after = (board_frame(scene, t) for t in (7.999, 8.0, 8.0+duration))
            self.assertEqual((before.phase, event.phase, after.phase), ('moving', 'removed', 'returned'))
            self.assertGreater(event.z, 20)
            self.assertEqual(after.z, BOARD_Z)
            self.assertAlmostEqual(after.x, event.x)

    def test_invalid_inputs(self):
        for args in [('nonsense', 0), ('straight', math.nan), ('curve', -1), ('static', 0, math.inf)]:
            with self.assertRaises(ValueError):
                board_frame(*args)

    def test_measured_box_and_static_scene(self):
        world = ET.parse(WORLD).getroot().find('world')
        panel = world.find("model[@name='p2_board']")
        self.assertEqual(tuple(map(float, panel.findtext('pose').split()))[:3], (BOARD_X, 0.0, BOARD_Z))
        for shape in ('visual', 'collision'):
            self.assertEqual(tuple(map(float, panel.findtext(f'link/{shape}/geometry/box/size').split())),
                             (0.02, 0.5, 0.3))
        self.assertIsNone(world.find("model[@name='target_person']"))

    def test_lighting_only_changes_light_and_preserves_board(self):
        before = ET.parse(WORLD).getroot().find('world')
        with tempfile.TemporaryDirectory() as tmp:
            for preset in lighting.PRESETS:
                out = Path(tmp) / (preset + '.world')
                lighting.make_world(WORLD, out, preset)
                after = ET.parse(out).getroot().find('world')
                self.assertEqual([ET.tostring(x) for x in before.findall('model')],
                                 [ET.tostring(x) for x in after.findall('model')])
                self.assertEqual(after.findtext('scene/ambient'), lighting.PRESETS[preset][0])
                with self.assertRaises(FileExistsError):
                    lighting.make_world(WORLD, out, preset)

    def test_person_course_progress_without_return_and_with_room_clearance(self):
        for mode in ('straight', 'curve', 'stop_and_go'):
            for speed in (0.05, 0.15, 0.30):
                frames = [fixture_frame('person', mode, i / 10, speed) for i in range(2101)]
                self.assertTrue(all(a.x <= b.x for a, b in zip(frames, frames[1:])))
                self.assertTrue(all(2.2 <= f.x <= 11.2 and abs(f.y) <= 1.0 for f in frames))
                self.assertGreater(frames[600].x, frames[0].x + 1.0)
                self.assertTrue(all(abs(f.yaw) < 0.30 for f in frames))
        self.assertEqual(fixture_frame('person', 'stop_and_go', 4.0).x,
                         fixture_frame('person', 'stop_and_go', 6.99).x)
        self.assertGreater(fixture_frame('person', 'stop_and_go', 8).x,
                           fixture_frame('person', 'stop_and_go', 7).x)
        self.assertGreater(fixture_frame('person', 'curve', 28).y, 0.5)
        self.assertEqual(fixture_frame('person', 'straight', 105).phase, 'end_hold')

    def test_v1_return_retained_as_explicit_stress_case(self):
        from go2_simulation.trajectories import compute_target_pose
        for t in (0., 6., 35., 40., 72.):
            ref = compute_target_pose('straight', t, 0.15)
            actual = fixture_frame('person', 'return_stress', t)
            self.assertEqual((actual.x, actual.y, actual.yaw), (ref[0], ref[1], ref[5]))
        self.assertLess(fixture_frame('person', 'return_stress', 40).x,
                        fixture_frame('person', 'return_stress', 35).x)
        with self.assertRaises(ValueError):
            fixture_frame('board', 'return_stress', 2)

    def test_person_original_geometry_and_disappearances(self):
        world = ET.parse(ROOT / 'worlds' / 'tracking_open.world').getroot().find('world')
        self.assertEqual(world.findtext("model[@name='target_person']/link/visual/geometry/mesh/uri"),
                         'file://media/models/stand.dae')
        for mode, end in [('loss_short', 9.), ('loss_long', 18.)]:
            gone = fixture_frame('person', mode, 8)
            returned = fixture_frame('person', mode, end)
            self.assertEqual((gone.phase, gone.z, returned.phase, returned.z),
                             ('removed', 30.0, 'returned', 0.0))
            self.assertEqual(gone.x, returned.x)

    def test_person_lighting_preserves_v1_models_and_normal_light(self):
        original = ROOT / 'worlds' / 'tracking_open.world'
        world = ET.parse(original).getroot().find('world')
        with tempfile.TemporaryDirectory() as tmp:
            for preset in lighting.PRESETS:
                out = Path(tmp) / (preset + '.world')
                lighting.make_world(original, out, preset)
                after = ET.parse(out).getroot().find('world')
                self.assertEqual([ET.tostring(x) for x in world.findall('model')],
                                 [ET.tostring(x) for x in after.findall('model')])
                if preset == 'normal':
                    self.assertEqual(ET.tostring(world.find('light')), ET.tostring(after.find('light')))
                else:
                    self.assertEqual(after.findtext('light/direction'), lighting.PRESETS[preset][2])

    def test_contact_world_complete_and_unchanged_person_geometry(self):
        # Every non-ground collision is monitored by a dedicated plugin and topic.
        for filename in ('p2_person.world', 'p2_exhibit.world'):
            world = ET.parse(ROOT / 'worlds' / filename).getroot().find('world')
            topics = set()
            for model in world.findall('model'):
                if model.attrib['name'] == 'ground_plane':
                    continue
                for link in model.findall('link'):
                    expected = {c.attrib['name'] for c in link.findall('collision')}
                    covered = set()
                    for sensor in link.findall('sensor'):
                        if sensor.get('type') != 'contact':
                            continue
                        self.assertEqual(sensor.findtext('always_on'), 'true')
                        self.assertEqual(sensor.findtext('update_rate'), '50')
                        covered.add(sensor.findtext('contact/collision'))
                        plugin = sensor.find('plugin')
                        self.assertEqual(plugin.get('filename'), 'libgazebo_ros_bumper.so')
                        topic = plugin.findtext('ros/remapping').split(':=')[1]
                        self.assertNotIn(topic, topics)
                        topics.add(topic)
                        link.remove(sensor)
                    self.assertEqual(expected, covered)
            self.assertIn('/p2/contacts/target', topics)
            self.assertEqual(len(topics), 9 if filename == 'p2_person.world' else 5)
            if filename == 'p2_person.world':
                before = ET.parse(ROOT / 'worlds' / 'tracking_open.world').getroot().find('world')
                # Ignore whitespace nodes introduced by sensor declarations.
                def normalized(node):
                    return node.tag, node.attrib, (node.text or '').strip(), tuple(normalized(x) for x in node)
                self.assertEqual(normalized(world), normalized(before))
