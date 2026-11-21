#!/usr/bin/env python3
"""Writes a stub job folder (world.sdf + mission.json) until W1's generator lands.

Claude-written, 2026-11-20. STUB: follows section 6.3 of REQUIREMENTS.md and decision D3
(about 2.0 x 1.5 m of paper, 4 lines, one not parallel, 4 boxes 0.3 m tall). The world
is in the drawing frame: Gazebo world = map = drawing coordinates, metres.

    python3 project/sim/tests/fixtures/make_stub_job.py   # rewrites stub_job/
"""

import json
import math
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stub_job")
BOXES = [("BOX1", 0.20, 1.30, 0.20, 0.15), ("BOX2", 1.00, 1.38, 0.25, 0.15),
         ("BOX3", 1.82, 1.25, 0.15, 0.25), ("BOX4", 1.80, 0.18, 0.20, 0.20)]   # id, cx, cy, sx, sy
HEIGHT = 0.3
LINES = [("L1", [[0.5, 0.5], [1.5, 0.5]]), ("L2", [[0.5, 0.9], [1.4, 0.9]]),
         ("L3", [[1.6, 0.4], [1.6, 1.1]]), ("L4", [[0.6, 1.15], [1.2, 0.7]])]
DOCK = {"x": 0.3, "y": 0.3, "heading_deg": 0.0}


def box_model(name, cx, cy, sx, sy):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx} {cy} {HEIGHT / 2} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx} {sy} {HEIGHT}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {HEIGHT}</size></box></geometry>
          <material><ambient>0.55 0.4 0.25 1</ambient><diffuse>0.55 0.4 0.25 1</diffuse></material></visual>
      </link>
    </model>
"""


def world_sdf():
    boxes = "".join(box_model(*b) for b in BOXES)
    return f"""<?xml version="1.0"?>
<!-- STUB world (project/sim/tests/fixtures/make_stub_job.py), Claude-written 2026-11-20:
     2.0 x 1.5 m paper at the drawing origin, 4 boxes 0.3 m tall. -->
<sdf version="1.8">
  <world name="stub_job">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <scene><ambient>0.7 0.7 0.7 1</ambient><background>0.75 0.85 0.95 1</background></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.3 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material></visual>
      </link>
    </model>
    <model name="paper">
      <static>true</static>
      <pose>1.0 0.75 0.0001 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>2.0 1.5 0.0002</size></box></geometry>
          <material><ambient>0.97 0.97 0.97 1</ambient><diffuse>0.97 0.97 0.97 1</diffuse></material></visual>
      </link>
    </model>
{boxes}  </world>
</sdf>
"""


def mission():
    obstacles = [{"id": b[0], "layer": "EQUIPMENT", "height_m": HEIGHT,
                  "polygon": [[b[1] - b[3] / 2, b[2] - b[4] / 2], [b[1] + b[3] / 2, b[2] - b[4] / 2],
                              [b[1] + b[3] / 2, b[2] + b[4] / 2], [b[1] - b[3] / 2, b[2] + b[4] / 2]]}
                 for b in BOXES]
    lines = [{"id": i, "points": p, "length_m": round(math.dist(p[0], p[1]), 4)} for i, p in LINES]
    return {"plan": "stub_job", "sha256": "stub", "units": "m",
            "bounds": [[0.0, 0.0], [2.0, 1.5]], "dock": DOCK, "lines": lines,
            "obstacles": obstacles, "landmarks": [], "warnings": ["STUB fixture from W2, not W1's generator"]}


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "world.sdf"), "w", encoding="utf-8") as f:
        f.write(world_sdf())
    with open(os.path.join(OUT, "mission.json"), "w", encoding="utf-8") as f:
        json.dump(mission(), f, indent=2)
    print("wrote", OUT)
