#!/usr/bin/env python3
"""Generate pickup.sdf from PX4's default.sdf by adding coloured cubes and a drop marker."""
import pathlib

WORLDS = pathlib.Path.home() / 'PX4-Autopilot/Tools/simulation/gz/worlds'

COLORS = {
    'red': (1, 0, 0),
    'green': (0, 1, 0),
    'blue': (0, 0, 1),
    'yellow': (1, 1, 0),
}

CUBE_SIZE = 0.1    # metres
CUBE_MASS = 0.05   # kg

# name, colour, x, y  (metres, Gazebo world frame)
CUBES = [
    ('cube_red',   'red',    1.5,  0.0),
    ('cube_green', 'green',  1.5,  1.2),
    ('cube_blue',  'blue',   1.5, -1.2),
]

# name, colour, x, y, side length in metres
MARKER = ('drop_marker', 'yellow', -1.5, 0.0, 0.6)


def cube_sdf(name, colour, x, y, size=CUBE_SIZE, mass=CUBE_MASS):
    r, g, b = COLORS[colour]
    inertia = mass / 12.0 * (2 * size * size)
    return f'''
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
    </model>'''


def marker_sdf(name, colour, x, y, side):
    r, g, b = COLORS[colour]
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} 0.005 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{side} {side} 0.01</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>
      </link>
    </model>'''


def main():
    text = (WORLDS / 'default.sdf').read_text()
    if '<world name="default">' not in text:
        raise SystemExit('Could not find <world name="default"> in default.sdf')
    text = text.replace('<world name="default">', '<world name="pickup">', 1)

    extra = ''.join(cube_sdf(*c) for c in CUBES) + marker_sdf(*MARKER)
    end = text.rfind('</world>')
    text = text[:end] + extra + '\n  ' + text[end:]

    out = WORLDS / 'pickup.sdf'
    out.write_text(text)
    print(f'Wrote {out} with {len(CUBES)} cubes and 1 marker')


if __name__ == '__main__':
    main()