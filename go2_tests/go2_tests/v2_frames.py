"""Keep slow PNG compression and filesystem writes off the ROS executor."""
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


def _save_png(path, pixels, phase, image_stamp_ns):
    from PIL import Image
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(pixels).save(path)
    path.with_suffix('.json').write_text(
        json.dumps(dict(image=path.name, phase=phase, image_stamp_ns=image_stamp_ns)) + '\n',
        encoding='utf-8')


class PhaseFrameWriter:
    def __init__(self, save_function=_save_png):
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='phase_png')
        self.save_function = save_function
        self.jobs = []
        self.closed = False

    def submit(self, path, pixels, *, phase, image_stamp_ns):
        if self.closed:
            raise RuntimeError('Frame writer already closed')
        job = self.pool.submit(self.save_function, path, pixels, phase, image_stamp_ns)
        self.jobs.append(job)
        return job

    def close(self):
        if not self.closed:
            self.closed = True
            self.pool.shutdown(wait=True)
            for job in self.jobs:
                job.result()
