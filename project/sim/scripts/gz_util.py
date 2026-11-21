"""Small helpers shared by the sim nodes: Gazebo (Fortress) service calls, SDF snippets,
world preparation, cad_offsets.yaml and mission.json reading.

Claude-written, 2026-11-20. Gazebo services are called through the `ign service` command
line (Fortress has no Python transport bindings in this image). Each call takes ~0.1-0.3 s,
so callers batch work: create_multiple spawns many entities in one call.
"""

from __future__ import annotations

import json
import math
import os
import re
import subprocess
import xml.etree.ElementTree as ET

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.dirname(HERE)
DEFAULT_OFFSETS = os.path.join(SIM_DIR, "robot", "cad_offsets.yaml")
ACTOR_MESH_DIR = "/opt/sim_models/actor"

# System plugins every world needs for this robot (W1's world.sdf may omit some).
REQUIRED_PLUGINS = [
    ("ignition-gazebo-physics-system", "ignition::gazebo::systems::Physics", ""),
    ("ignition-gazebo-user-commands-system", "ignition::gazebo::systems::UserCommands", ""),
    ("ignition-gazebo-scene-broadcaster-system", "ignition::gazebo::systems::SceneBroadcaster", ""),
    ("ignition-gazebo-sensors-system", "ignition::gazebo::systems::Sensors",
     "<render_engine>ogre2</render_engine>"),
    ("ignition-gazebo-imu-system", "ignition::gazebo::systems::Imu", ""),
]


# ----- files -----
def load_offsets(path: str | None = None) -> dict:
    with open(path or DEFAULT_OFFSETS, encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_dock(mission_path: str | None) -> tuple[float, float, float]:
    """Dock pose (x, y, yaw rad) from mission.json (section 6.3); (0, 0, 0) if absent."""
    if not mission_path or not os.path.exists(mission_path):
        return 0.0, 0.0, 0.0
    with open(mission_path, encoding="utf-8") as f:
        dock = json.load(f).get("dock", {})
    return (float(dock.get("x", 0.0)), float(dock.get("y", 0.0)),
            math.radians(float(dock.get("heading_deg", 0.0))))


def prepare_world(src: str, dst: str) -> str:
    """Copy world.sdf to dst, adding any missing system plugin. Returns the world name."""
    tree = ET.parse(src)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError(f"{src}: no <world> element")
    present = {p.get("filename", "").replace("gz-sim-", "ignition-gazebo-")
               for p in world.findall("plugin")}
    for filename, name, inner in REQUIRED_PLUGINS:
        if filename not in present:
            plugin = ET.fromstring(f'<plugin filename="{filename}" name="{name}">{inner}</plugin>')
            world.insert(0, plugin)
    os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
    tree.write(dst, encoding="unicode", xml_declaration=True)
    return world.get("name", "default")


def world_name(sdf_path: str) -> str:
    world = ET.parse(sdf_path).getroot().find("world")
    return world.get("name", "default") if world is not None else "default"


# ----- Gazebo service calls -----
def _proto_string(text: str) -> str:
    """Quote text for a protobuf text-format string field."""
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"').replace("\n", " ") + '"'


def ign_service(service: str, reqtype: str, reptype: str, req: str,
                timeout_ms: int = 5000) -> tuple[bool, str]:
    cmd = ["ign", "service", "-s", service, "--reqtype", reqtype, "--reptype", reptype,
           "--timeout", str(timeout_ms), "--req", req]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_ms / 1000 + 5)
    except subprocess.TimeoutExpired:
        return False, "timeout"
    text = (out.stdout + out.stderr).strip()
    return ("data: true" in text), text


def spawn_sdf(world: str, sdfs: list[str], timeout_ms: int = 5000) -> tuple[bool, str]:
    """Spawn one or more <sdf> strings in one call (EntityFactory_V)."""
    if not sdfs:
        return True, ""
    if len(sdfs) == 1:
        return ign_service(f"/world/{world}/create", "ignition.msgs.EntityFactory",
                           "ignition.msgs.Boolean", "sdf: " + _proto_string(sdfs[0]), timeout_ms)
    req = " ".join("data { sdf: " + _proto_string(s) + " }" for s in sdfs)
    return ign_service(f"/world/{world}/create_multiple", "ignition.msgs.EntityFactory_V",
                       "ignition.msgs.Boolean", req, timeout_ms)


def spawn_with_retry(spawn, attempts: int = 3) -> tuple[bool, str, int]:
    """Call spawn() (-> (ok, text)) until it succeeds, at most `attempts` times.

    Under load Gazebo can take longer than the 5 s service timeout to answer (seen in live
    S5 and S6 runs: an ink batch was lost, the camera saw a 5 cm gap and the line check
    rightly stopped the line). Retry with the SAME model name: Gazebo's create service
    queues the request, so if the timed-out call did land, the retry is refused by name
    and nothing is drawn twice. Returns (ok, last text, calls made).
    Added 2026-11-21 (Claude-written)."""
    text = ""
    for i in range(1, attempts + 1):
        ok, text = spawn()
        if ok:
            return True, text, i
    return False, text, attempts


def remove_entity(world: str, name: str, kind: str = "MODEL") -> tuple[bool, str]:
    """kind: MODEL or ACTOR (ignition.msgs.Entity.Type)."""
    return ign_service(f"/world/{world}/remove", "ignition.msgs.Entity", "ignition.msgs.Boolean",
                       f'name: "{name}" type: {kind}')


# ----- SDF snippets -----
VALID_ID = re.compile(r"^[A-Za-z][A-Za-z0-9_]{0,40}$")


def box_sdf(name: str, x: float, y: float, yaw: float, sx: float, sy: float, sz: float,
            rgba: str = "0.8 0.45 0.1 1") -> str:
    return (f"<sdf version='1.8'><model name='{name}'><static>true</static>"
            f"<pose>{x:.4f} {y:.4f} {sz / 2:.4f} 0 0 {yaw:.4f}</pose><link name='link'>"
            f"<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
            f"<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
            f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>"
            f"</link></model></sdf>")


def standing_person_sdf(name: str, x: float, y: float, yaw: float) -> str:
    """A static person: two legs (what the 0.13 m-high lidar sees), torso and head."""
    parts = [
        ("leg_l", f"0 0.09 0.42 0 0 0", "<cylinder><radius>0.06</radius><length>0.84</length></cylinder>"),
        ("leg_r", f"0 -0.09 0.42 0 0 0", "<cylinder><radius>0.06</radius><length>0.84</length></cylinder>"),
        ("torso", f"0 0 1.15 0 0 0", "<box><size>0.22 0.40 0.62</size></box>"),
        ("head", f"0 0 1.58 0 0 0", "<sphere><radius>0.11</radius></sphere>"),
    ]
    body = ""
    for pname, pose, geom in parts:
        body += (f"<collision name='{pname}_c'><pose>{pose}</pose><geometry>{geom}</geometry></collision>"
                 f"<visual name='{pname}_v'><pose>{pose}</pose><geometry>{geom}</geometry>"
                 f"<material><ambient>0.2 0.3 0.6 1</ambient><diffuse>0.2 0.3 0.6 1</diffuse></material></visual>")
    return (f"<sdf version='1.8'><model name='{name}'><static>true</static>"
            f"<pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.4f}</pose><link name='link'>{body}</link></model></sdf>")


WALK_SPEED = 0.4        # m/s, a slow walk
WALK_TURN_S = 0.8       # s to turn round at each end
WALK_HOLD_S = 3600.0    # a "walk once" actor stands at its end this long
# Default of sim_objects' person_speed_mps parameter: S4's slow crossing (W8, 2026-11-21).
# WALK_SPEED stays the default of the helpers below for callers that pass no speed.
PERSON_SPEED_DEFAULT = 0.15


def valid_speed(speed: float) -> float:
    """An actor speed kept between 0.05 and 2 m/s; a bad value falls back to the default."""
    if not math.isfinite(speed) or speed <= 0.0:
        return PERSON_SPEED_DEFAULT
    return min(max(speed, 0.05), 2.0)


def walk_waypoints(x0: float, y0: float, x1: float, y1: float, speed: float = WALK_SPEED,
                   loop: bool = True) -> list[tuple[float, float, float, float]]:
    """(time, x, y, yaw) of the actor's script. Looping: walk out, turn round on the spot,
    walk back, turn round; the last time is the loop period. Not looping: walk out once."""
    dist = math.hypot(x1 - x0, y1 - y0)
    out_yaw = math.atan2(y1 - y0, x1 - x0)
    back_yaw = out_yaw + math.pi
    t_walk = max(dist / speed, 0.5)
    turn = WALK_TURN_S
    if not loop:            # walk out, then stand at the end for WALK_HOLD_S (see walking_person_sdf)
        return [(0.0, x0, y0, out_yaw), (t_walk, x1, y1, out_yaw), (t_walk + WALK_HOLD_S, x1, y1, out_yaw)]
    return [(0.0, x0, y0, out_yaw), (t_walk, x1, y1, out_yaw), (t_walk + turn, x1, y1, back_yaw),
            (2 * t_walk + turn, x0, y0, back_yaw), (2 * t_walk + 2 * turn, x0, y0, out_yaw)]


def walk_position(t: float, x0: float, y0: float, x1: float, y1: float,
                  speed: float = WALK_SPEED, loop: bool = True) -> tuple[float, float]:
    """Where the walking actor is t seconds after its script started (looping, or once and
    then standing at the end)."""
    wps = walk_waypoints(x0, y0, x1, y1, speed, loop)
    t = t % wps[-1][0] if loop else min(max(t, 0.0), wps[-1][0])
    for (ta, xa, ya, _), (tb, xb, yb, _) in zip(wps, wps[1:]):
        if t <= tb:
            f = 0.0 if tb == ta else (t - ta) / (tb - ta)
            return xa + f * (xb - xa), ya + f * (yb - ya)
    return wps[-1][1], wps[-1][2]


def walking_person_sdf(name: str, x0: float, y0: float, x1: float, y1: float,
                       speed: float = WALK_SPEED, start_s: float = 0.0, loop: bool = True) -> str:
    """A Gazebo actor walking back and forth between two points (looping script).

    Gazebo plays an actor's script on the world's sim time, not from the moment the actor is
    created: an actor spawned at sim time 30.8 s started 13 s into its 17.6 s loop, walking the
    other way from where objects.csv said (live S4, W8 2026-11-21). delay_start = start_s (the
    sim time of the insert) makes the script start at the insert, as walk_position assumes.
    loop=False: one crossing, then the actor stands at (x1, y1) for WALK_HOLD_S. (Removing an
    actor does not take it out of the lidar's rendering in Fortress: a removed looping actor
    went on walking through every later scan in live S4, W8.) The SDF script still loops, with
    the long stand as its last waypoint: with <loop>false</loop> and two waypoints the lidar
    saw the actor's legs stop 30 cm into the walk while the script went on (live S4, W8)."""
    wps = walk_waypoints(x0, y0, x1, y1, speed, loop)
    waypoints = "".join(f"<waypoint><time>{t:.2f}</time><pose>{px:.4f} {py:.4f} 1.0 0 0 {yaw:.4f}</pose></waypoint>"
                        for t, px, py, yaw in wps)
    mesh = os.path.join(ACTOR_MESH_DIR, "walk.dae")
    return (f"<sdf version='1.8'><actor name='{name}'>"
            f"<skin><filename>file://{mesh}</filename><scale>1.0</scale></skin>"
            f"<animation name='walking'><filename>file://{mesh}</filename>"
            f"<interpolate_x>true</interpolate_x></animation>"
            f"<script><loop>true</loop><delay_start>{max(start_s, 0.0):.3f}</delay_start><auto_start>true</auto_start>"
            f"<trajectory id='0' type='walking'>{waypoints}</trajectory></script></actor></sdf>")


def ink_segment_visual(i: int, x0: float, y0: float, x1: float, y1: float,
                       width: float, thickness: float = 0.0002, z_bottom: float = 0.0005) -> str:
    """One visual: a thin dark flat box from (x0, y0) to (x1, y1), in world coordinates.
    It sits from z_bottom up: W1's paper sheet is just below 0.0005 m."""
    length = math.hypot(x1 - x0, y1 - y0) + width   # overlap the joints, like a round pen tip
    cx, cy, yaw = (x0 + x1) / 2, (y0 + y1) / 2, math.atan2(y1 - y0, x1 - x0)
    return (f"<visual name='s{i}'><pose>{cx:.5f} {cy:.5f} {z_bottom + thickness / 2:.5f} 0 0 {yaw:.5f}</pose>"
            f"<geometry><box><size>{length:.5f} {width} {thickness}</size></box></geometry>"
            f"<material><ambient>0.02 0.02 0.02 1</ambient><diffuse>0.02 0.02 0.02 1</diffuse>"
            f"<specular>0 0 0 1</specular></material><cast_shadows>false</cast_shadows></visual>")


def ink_model_sdf(name: str, visuals: list[str]) -> str:
    """A static model with no collision: ink must not be felt by wheels or seen by the lidar."""
    return (f"<sdf version='1.8'><model name='{name}'><static>true</static><pose>0 0 0 0 0 0</pose>"
            f"<link name='link'>{''.join(visuals)}</link></model></sdf>")
