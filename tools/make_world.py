#!/usr/bin/env python3
# Generate PX4 Gazebo pickup.sdf with coloured cubes and two ArUco markers.
import pathlib
import shutil

WORLDS = pathlib.Path.home() / "PX4-Autopilot/Tools/simulation/gz/worlds"
TOOLS = pathlib.Path(__file__).resolve().parent

COLORS = {"red": (1, 0, 0), "green": (0, 1, 0),
          "blue": (0, 0, 1), "yellow": (1, 1, 0)}
CUBE_SIZE = 0.1
CUBE_MASS = 0.05

# Existing cube positions are unchanged.
CUBES = [
    ("cube_red", "red", 1.5, 0.0),
    ("cube_green", "green", 1.5, 1.2),
    ("cube_blue", "blue", 1.5, -1.2),
]

# name, ID, x, y, black/white marker square side (metres).
# Assumption: PX4's default Gazebo spawn is at world origin (0, 0).
ARUCO_MARKERS = [
    ("aruco_start", 0, 0.0, 0.0, 0.20),
    ("aruco_destination", 1, -1.5, 0.0, 0.20),
]


def cube_sdf(name, colour, x, y, size=CUBE_SIZE, mass=CUBE_MASS):
    r, g, b = COLORS[colour]
    inertia = mass / 12.0 * (2 * size * size)
    return f"""
    <model name="{name}">
      <pose>{x} {y} {size / 2} 0 0 0</pose>
      <link name="link">
        <inertial>
          <mass>{mass}</mass>
          <inertia>
            <ixx>{inertia}</ixx><iyy>{inertia}</iyy><izz>{inertia}</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <visual name="visual">
          <geometry><box><size>{size} {size} {size}</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>
        <collision name="collision">
          <geometry><box><size>{size} {size} {size}</size></box></geometry>
        </collision>
      </link>
    </model>"""


def aruco_sdf(name, marker_id, x, y, side, texture_filename):
    # PNG has a 5% white margin on each side of the marker's 800 px square.
    plane_side = side * 1.10
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} 0.001 0 0 0</pose>
      <link name="link">
        <visual name="aruco_visual">
          <geometry>
            <plane><normal>0 0 1</normal><size>{plane_side} {plane_side}</size></plane>
          </geometry>
          <material>
            <ambient>1 1 1 1</ambient>
            <diffuse>1 1 1 1</diffuse>
            <pbr><metal>
              <albedo_map>{texture_filename}</albedo_map>
              <metalness>0</metalness>
              <roughness>1</roughness>
            </metal></pbr>
          </material>
        </visual>
      </link>
    </model>"""


def main():
    default_world = WORLDS / "default.sdf"
    if not default_world.exists():
        raise SystemExit(f"Cannot find {default_world}")

    text = default_world.read_text()
    if '<world name="default">' not in text:
        raise SystemExit("Could not find <world name=default> in default.sdf")
    text = text.replace('<world name="default">', '<world name="pickup">', 1)

    texture_names = {0: "aruco_start_id0.png",
                     1: "aruco_destination_id1.png"}
    for filename in texture_names.values():
        src = TOOLS / filename
        if not src.exists():
            raise SystemExit(
                f"Missing {src}. Copy both ArUco PNGs into ~/drone_ws/tools/"
            )
        shutil.copy2(src, WORLDS / filename)

    extra = "".join(cube_sdf(*cube) for cube in CUBES)
    extra += "".join(
        aruco_sdf(name, marker_id, x, y, side, texture_names[marker_id])
        for name, marker_id, x, y, side in ARUCO_MARKERS
    )

    end = text.rfind("</world>")
    if end < 0:
        raise SystemExit("Could not find </world> in default.sdf")
    text = text[:end] + extra + "\n  " + text[end:]

    out = WORLDS / "pickup.sdf"
    out.write_text(text)
    print(f"Wrote {out}: {len(CUBES)} cubes, {len(ARUCO_MARKERS)} ArUco markers")
    print("ID 0 start: (0, 0); ID 1 destination: (-1.5, 0)")


if __name__ == "__main__":
    main()
