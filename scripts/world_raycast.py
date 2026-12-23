#!/usr/bin/env python3
"""world_raycast.py: floor points that survive the node's -0.3 m cut when the body pitches,
with the cut in the sensor frame and with level_frame (the cloud turned level first, exact attitude).
Ray-casts the shapes of config/perception_world.world in MuJoCo, robot at the origin, with the VLP-16
settings of unitree-go2-ros2 (velodyne.xacro at 5f69a9f: 440 x 16 rays, +-15 deg, 0.9 m minimum, 8 mm noise;
mount 0.2 m forward and 0.1177 m above the trunk; gait.yaml nominal_height 0.225 m). A model, not a Gazebo log."""
import mujoco
import numpy as np

WORLD = '''<mujoco><worldbody><geom name="floor" type="plane" size="50 50 .1"/>
<geom type="box" size=".1 2 .5" pos="3 0 .5"/><geom type="box" size=".1 2 .5" pos="-3 0 .5"/>
<geom type="box" size=".25 .25 .25" pos="2 1.5 .25"/><geom type="box" size=".25 .25 .25" pos="-2 -1.5 .25"/>
<geom type="cylinder" size=".3 .5" pos="0 2.5 .5"/><geom type="sphere" size=".5" pos=".644691 -2.88706 .5"/>
</worldbody></mujoco>'''
m = mujoco.MjModel.from_xml_string(WORLD)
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
    kept, floor = raw & (z >= -.3) & (z <= 5.), raw & (geom == 0)
    level = raw & (up >= -.3) & (up <= 5.)
    print(f'pitch {deg} deg: raw {raw.sum()}, floor {floor.sum()}, kept {kept.sum()}, floor kept {(kept & floor).sum()}, '
          f'level_frame: kept {level.sum()}, floor kept {(level & floor).sum()}')
