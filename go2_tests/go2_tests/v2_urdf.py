"""Read the installed kinematic URDF for footprint and camera metric preflight."""
import math
import subprocess
import xml.etree.ElementTree as ET

import numpy as np


def transform(xyz=(0., 0., 0.), rpy=(0., 0., 0.)):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    result = np.eye(4)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                      [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    result[:3, 3] = xyz
    return result


def installed_model(xacro_path):
    text = subprocess.check_output(['xacro', str(xacro_path), 'sim_mode:=kinematic'], text=True)
    root = ET.fromstring(text)
    transforms = {'base': np.eye(4)}
    joints = list(root.findall('joint'))
    while joints:
        remaining = []
        for joint in joints:
            parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
            if parent not in transforms:
                remaining.append(joint)
                continue
            if joint.get('type') != 'fixed':
                raise ValueError('V2 geometry preflight requires the frozen kinematic URDF')
            origin = joint.find('origin')
            xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()] if origin is not None else [0.]*3
            rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()] if origin is not None else [0.]*3
            transforms[child] = transforms[parent] @ transform(xyz, rpy)
        if len(remaining) == len(joints):
            raise ValueError('URDF tree is not rooted at the Gazebo base link')
        joints = remaining
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    count = 0
    for link in root.findall('link'):
        for collision in link.findall('collision'):
            origin = collision.find('origin')
            xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()] if origin is not None else [0.]*3
            rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()] if origin is not None else [0.]*3
            t = transforms[link.get('name')] @ transform(xyz, rpy)
            g = collision.find('geometry')[0]
            if g.tag == 'box':
                extent = np.abs(t[:3, :3]) @ (np.array([float(v) for v in g.get('size').split()])/2.)
            elif g.tag == 'sphere':
                extent = np.ones(3)*float(g.get('radius'))
            elif g.tag == 'cylinder':
                extent = float(g.get('radius'))*np.sqrt(t[:3, 0]**2+t[:3, 1]**2)+float(g.get('length'))/2.*np.abs(t[:3, 2])
            else:
                raise ValueError(f'Unmeasured collision primitive: {g.tag}')
            lo, hi = np.minimum(lo, t[:3, 3]-extent), np.maximum(hi, t[:3, 3]+extent)
            count += 1
    if count == 0 or max(abs(lo[0]), abs(hi[0])) > .50 or max(abs(lo[1]), abs(hi[1])) > .30:
        raise ValueError(f'Robot collision envelope exceeds the declared .50/.30 box: {lo}, {hi}')
    return transforms['camera_optical_frame'], dict(collision_count=count, min_xyz=lo.tolist(), max_xyz=hi.tolist())


def camera_bearing(robot, person, camera_transform):
    # Gazebo model pose is the URDF base pose. Person center is at 0.95 m.
    base = transform((robot[0], robot[1], robot[3]), (0., 0., robot[2]))
    camera_point = np.linalg.solve(base @ camera_transform, [person[0], person[1], person[3]+.95, 1.])
    return math.atan2(-camera_point[0], camera_point[2])
