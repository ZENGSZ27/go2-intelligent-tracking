"""Local simulation image transport must not leak into real-mode configuration."""
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def test_sim_image_transport_default_and_caller_override():
    root = Path(__file__).resolve().parents[2]
    profile = root / 'go2_bringup/config/fastdds_sim.xml'

    def environment(mode, existing=None):
        env = dict(os.environ, GO2_REAL_IFACE='lo')
        env.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
        if existing is not None:
            env['FASTRTPS_DEFAULT_PROFILES_FILE'] = existing
        command = 'source scripts/env.sh "$1" && printf "%s\\n" "${FASTRTPS_DEFAULT_PROFILES_FILE-}"'
        return subprocess.check_output(['bash', '-c', command, 'transport_probe', mode],
                                       cwd=root, env=env, text=True).strip()

    assert environment('sim') == str(profile)
    assert environment('sim', '/tmp/caller_selected.xml') == '/tmp/caller_selected.xml'
    assert environment('real', str(profile)) == ''
    assert environment('real', '/tmp/caller_selected.xml') == '/tmp/caller_selected.xml'
    tree = ET.parse(profile)
    descriptors = tree.findall('.//{*}transport_descriptor')
    shm = next(item for item in descriptors if item.find('{*}type').text == 'SHM')
    assert int(shm.find('{*}segment_size').text) >= 8 * 1280 * 720 * 3
    assert int(shm.find('{*}maxMessageSize').text) >= 1280 * 720 * 3
    udp = next(item for item in descriptors if item.find('{*}type').text == 'UDPv4')
    assert [item.text for item in udp.findall('.//{*}address')] == ['127.0.0.1']
