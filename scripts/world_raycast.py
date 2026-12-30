#!/usr/bin/env python3
"""world_raycast.py: floor points that survive the node's -0.3 m cut when the body pitches,
with the cut in the sensor frame and with level_frame (the cloud turned level first, exact attitude).
Ray-casts the shapes of config/perception_world.world in MuJoCo, robot at the origin, with the VLP-16
settings of unitree-go2-ros2 (velodyne.xacro at 5f69a9f: 440 x 16 rays, +-15 deg, 0.9 m minimum, 8 mm noise;
mount 0.2 m forward and 0.1177 m above the trunk; gait.yaml nominal_height 0.225 m). A model, compared with
Gazebo's own sensor in runs/claims_2026-12-24.json ("gazebo_check")."""
import xml.etree.ElementTree as ET
from pathlib import Path

WORLD = Path(__file__).resolve().parent.parent / 'config/perception_world.world'


def numbers(node, tag):
    return [float(v) for v in node.findtext(tag).split()]


def shapes(path=WORLD):
    """{model: (MuJoCo type, half sizes, position)}, as Gazebo loads the world: the <state> block at the end of the
    file overrides the pose of a model and multiplies its size by <scale>. Reading <model> alone gives wrong sizes."""
    world = ET.parse(path).getroot().find('world')
    out = {}
    for model in world.findall('model'):
        state = world.find(f"state/model[@name='{model.get('name')}']")
        pos, scale = numbers(state, 'pose'), numbers(state, 'scale')
        assert not any(pos[3:]), 'rotated model: not supported here'
        shape = model.find('link/collision/geometry')[0]
        if shape.tag == 'box':
            size = [v * k / 2 for v, k in zip(numbers(shape, 'size'), scale)]
        elif shape.tag == 'sphere':
            size = [numbers(shape, 'radius')[0] * scale[0]]
        elif shape.tag == 'cylinder':
            size = [numbers(shape, 'radius')[0] * scale[0], numbers(shape, 'length')[0] * scale[2] / 2]
        else:
            size = [0, 0, .1]  # plane: infinite in both simulators
        out[model.get('name')] = (shape.tag, size, pos[:3])
    return out


def main():
    import mujoco
    import numpy as np

    def text(values):
        return ' '.join(map(str, values))

    geoms = ''.join(f'<geom name="{name}" type="{kind}" size="{text(size)}" pos="{text(pos)}"/>'
                    for name, (kind, size, pos) in shapes().items())
    m = mujoco.MjModel.from_xml_string(f'<mujoco><worldbody>{geoms}</worldbody></mujoco>')
    ground = m.geom('ground_plane').id
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    a, e = np.meshgrid(np.linspace(-np.pi, np.pi, 440), np.radians(np.linspace(-15, 15, 16)))
    rays = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1).reshape(-1, 3)
    for deg in (0, 1, 2, 3):
        c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        origin = R @ [.2, 0, .1177] + [0, 0, .225]
        hit, geom = np.zeros(1, np.int32), []
        dist = []
        for ray in rays @ R.T:
            dist.append(mujoco.mj_ray(m, d, origin, ray, None, 1, -1, hit))
            geom.append(hit[0])
        dist, geom = np.array(dist), np.array(geom)
        raw = (geom >= 0) & (dist > .9) & (dist < 130)
        points = rays * (dist + np.random.default_rng(0).normal(0, .008, len(dist)))[:, None]
        z, up = points[:, 2], (points @ R.T)[:, 2]
        kept, floor = raw & (z >= -.3) & (z <= 5.), raw & (geom == ground)
        level = raw & (up >= -.3) & (up <= 5.)
        print(f'pitch {deg} deg: raw {raw.sum()}, floor {floor.sum()}, kept {kept.sum()}, floor kept {(kept & floor).sum()}, '
              f'level_frame: kept {level.sum()}, floor kept {(level & floor).sum()}')


if __name__ == '__main__':
    main()
