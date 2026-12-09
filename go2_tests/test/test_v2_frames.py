import importlib
import importlib.util
import json
import threading
import pytest


def api():
    assert importlib.util.find_spec('go2_tests.v2_frames') is not None
    return importlib.import_module('go2_tests.v2_frames')


def test_png_writer_does_not_block_ros_callbacks_and_flushes_before_close():
    m = api()
    entered, release = threading.Event(), threading.Event()
    written = []
    def disk_write(path, pixels, phase, image_stamp_ns):
        entered.set()
        assert release.wait(2.)
        written.append(path)
    writer = m.PhaseFrameWriter(disk_write)
    try:
        future = writer.submit('phase.png', None, phase='following', image_stamp_ns=100)
        assert entered.wait(1.) and not future.done()
    finally:
        release.set()
        writer.close()
    assert written == ['phase.png']


def test_image_write_failure_is_reported_at_close():
    m = api()
    def fail(*args):
        raise OSError('disk failure')
    writer = m.PhaseFrameWriter(fail)
    writer.submit('phase.png', None, phase='following', image_stamp_ns=100)
    with pytest.raises(OSError, match='disk failure'):
        writer.close()
    writer.close()  # Cleanup remains idempotent after a reported failure.


def test_saved_png_has_phase_and_lossless_image_capture_time(tmp_path):
    import numpy as np
    from PIL import Image
    path = tmp_path/'frames'/'following.png'
    stamp = 1_234_567_890_987_654_321
    writer = api().PhaseFrameWriter()
    try:
        writer.submit(path, np.array([[[3, 7, 11]]], dtype=np.uint8),
                      phase='following', image_stamp_ns=stamp)
    finally:
        writer.close()
    with Image.open(path) as image:
        assert image.getpixel((0, 0)) == (3, 7, 11)
    metadata = json.loads(path.with_suffix('.json').read_text(encoding='utf-8'))
    assert metadata == {'image': 'following.png', 'phase': 'following', 'image_stamp_ns': stamp}
    assert type(metadata['image_stamp_ns']) is int
