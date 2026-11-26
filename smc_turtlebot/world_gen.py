"""Generate Gazebo (gz-sim / SDF 1.9) worlds with obstacles.

Used by the simulation launch file for ``world:=random`` and to (re)create
the static worlds shipped in ``worlds/``::

    ros2 run smc_turtlebot make_world --out worlds/obstacles.sdf --preset obstacles
    ros2 run smc_turtlebot make_world --out /tmp/w.sdf --n 10 --seed 4 \\
        --start 0 0 --goal 4 1.5
"""

import argparse

from .simulation import random_obstacles

HEADER = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>{cam_x} {cam_y} 9.0 0 1.2 1.5708</pose>
      </camera>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.85 0.85 0.82 1</ambient>
            <diffuse>0.85 0.85 0.82 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

FOOTER = """  </world>
</sdf>
"""

CYLINDER = """    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {hz:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
          <material><ambient>0.82 0.29 0.36 1</ambient><diffuse>0.82 0.29 0.36 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

BOX = """    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {hz:.3f} 0 0 {yaw:.3f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>
"""

WALL_COLOR = '0.45 0.47 0.52 1'
OBST_COLOR = '0.93 0.55 0.2 1'


def make_world_sdf(cylinders=(), boxes=(), arena=None, name='smc_world'):
    """cylinders: [(x, y, r)], boxes: [(x, y, sx, sy, yaw)],
    arena: (xmin, xmax, ymin, ymax) for surrounding walls or None."""
    cx = cy = 0.0
    if arena:
        cx, cy = (arena[0] + arena[1]) / 2, (arena[2] + arena[3]) / 2
    out = [HEADER.format(name=name, cam_x=cx, cam_y=cy - 4.0)]
    h = 0.4
    for i, (x, y, r) in enumerate(cylinders):
        out.append(CYLINDER.format(name='cyl_%d' % i, x=x, y=y, r=r, h=h, hz=h / 2))
    for i, (x, y, sx, sy, yaw) in enumerate(boxes):
        out.append(BOX.format(name='box_%d' % i, x=x, y=y, sx=sx, sy=sy, yaw=yaw,
                              h=h, hz=h / 2, color=OBST_COLOR))
    if arena:
        x0, x1, y0, y1 = arena
        t, wh = 0.1, 0.5
        walls = [((x0 + x1) / 2, y1, x1 - x0 + t, t), ((x0 + x1) / 2, y0, x1 - x0 + t, t),
                 (x0, (y0 + y1) / 2, t, y1 - y0 + t), (x1, (y0 + y1) / 2, t, y1 - y0 + t)]
        for i, (x, y, sx, sy) in enumerate(walls):
            out.append(BOX.format(name='wall_%d' % i, x=x, y=y, sx=sx, sy=sy, yaw=0.0,
                                  h=wh, hz=wh / 2, color=WALL_COLOR))
    out.append(FOOTER)
    return ''.join(out)


# Hand-placed obstacle course used by worlds/obstacles.sdf.  Designed around
# the default scenario start (0, 0) -> goal (4, 1.5), but also leaves room for
# circles / figure-eights started near the origin.
OBSTACLES_PRESET = {
    'cylinders': [(1.3, 0.45, 0.18), (2.5, 1.2, 0.22), (3.3, 0.2, 0.15),
                  (-1.2, 1.6, 0.2), (0.6, -1.6, 0.2), (4.6, -1.0, 0.25)],
    'boxes': [(2.0, -0.6, 0.35, 0.35, 0.4), (3.9, 2.4, 0.6, 0.2, 0.0),
              (-0.8, -1.0, 0.3, 0.5, 0.8)],
    'arena': (-2.5, 6.0, -3.0, 3.5),
}


def random_world_sdf(n, start, goal, seed=None, margin=1.5):
    sx, sy = start
    gx, gy = goal
    area = (min(sx, gx) - margin + 0.5, max(sx, gx) + margin - 0.5,
            min(sy, gy) - margin + 0.5, max(sy, gy) + margin - 0.5)
    cyl = random_obstacles(n, start, goal, seed=seed, keep_out=0.6, area=area,
                           r_range=(0.12, 0.28))
    arena = (min(sx, gx) - margin, max(sx, gx) + margin,
             min(sy, gy) - margin, max(sy, gy) + margin)
    return make_world_sdf(cylinders=cyl, arena=arena, name='smc_random'), cyl


def main(argv=None):
    ap = argparse.ArgumentParser(description='Generate a Gazebo world for smc_turtlebot')
    ap.add_argument('--out', required=True)
    ap.add_argument('--preset', choices=['obstacles', 'empty', 'random'], default='random')
    ap.add_argument('--n', type=int, default=8)
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--start', type=float, nargs=2, default=[0.0, 0.0])
    ap.add_argument('--goal', type=float, nargs=2, default=[4.0, 1.5])
    a = ap.parse_args(argv)
    if a.preset == 'obstacles':
        sdf = make_world_sdf(OBSTACLES_PRESET['cylinders'], OBSTACLES_PRESET['boxes'],
                             OBSTACLES_PRESET['arena'], name='smc_obstacles')
    elif a.preset == 'empty':
        sdf = make_world_sdf(name='smc_empty')
    else:
        sdf, _ = random_world_sdf(a.n, a.start, a.goal, a.seed)
    with open(a.out, 'w') as f:
        f.write(sdf)
    print('wrote', a.out)


if __name__ == '__main__':
    main()
