
import math
import os
import random
from pathlib import Path


CELL_SIZE = 2.0
WALL_THICKNESS = 0.18
WALL_HEIGHT = 1.0
OUTER_SIZE = 12.0

RED_RADIUS = 0.25
GREEN_RADIUS = 0.25


def carve_maze(cols, rows, seed):
    rng = random.Random(seed)

    visited = [[False for _ in range(cols)] for _ in range(rows)]
    walls_v = [[True for _ in range(cols + 1)] for _ in range(rows)]
    walls_h = [[True for _ in range(cols)] for _ in range(rows + 1)]

    stack = [(0, 0)]
    visited[0][0] = True

    while stack:
        cx, cy = stack[-1]
        neighbors = []

        for dx, dy, direction in [(1, 0, 'E'), (-1, 0, 'W'), (0, 1, 'N'), (0, -1, 'S')]:
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < cols and 0 <= ny < rows and not visited[ny][nx]:
                neighbors.append((nx, ny, direction))

        if not neighbors:
            stack.pop()
            continue

        nx, ny, direction = rng.choice(neighbors)

        if direction == 'E':
            walls_v[cy][cx + 1] = False
        elif direction == 'W':
            walls_v[cy][cx] = False
        elif direction == 'N':
            walls_h[cy + 1][cx] = False
        elif direction == 'S':
            walls_h[cy][cx] = False

        visited[ny][nx] = True
        stack.append((nx, ny))

    return walls_v, walls_h


def cell_center(ix, iy, cols, rows):
    x0 = -(cols * CELL_SIZE) / 2.0
    y0 = -(rows * CELL_SIZE) / 2.0
    x = x0 + ix * CELL_SIZE + CELL_SIZE / 2.0
    y = y0 + iy * CELL_SIZE + CELL_SIZE / 2.0
    return x, y


def make_wall(name, x, y, sx, sy):
    return f"""
        <collision name="{name}_col">
          <pose>{x:.3f} {y:.3f} 0.5 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
        </collision>
        <visual name="{name}_vis">
          <pose>{x:.3f} {y:.3f} 0.5 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
          <material>
            <ambient>0.58 0.53 0.48 1</ambient>
            <diffuse>0.66 0.60 0.55 1</diffuse>
          </material>
        </visual>
    """.rstrip()


def make_ball(name, x, y, color):
    if color == 'red':
        ambient = '0.9 0.1 0.1 1'
        diffuse = '1.0 0.1 0.1 1'
    else:
        ambient = '0.1 0.8 0.1 1'
        diffuse = '0.1 0.95 0.1 1'

    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.25 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><sphere><radius>0.25</radius></sphere></geometry>
        </collision>
        <visual name="visual">
          <geometry><sphere><radius>0.25</radius></sphere></geometry>
          <material>
            <ambient>{ambient}</ambient>
            <diffuse>{diffuse}</diffuse>
          </material>
        </visual>
      </link>
    </model>
    """.rstrip()


def build_world(seed=42, cols=6, rows=6):
    rng = random.Random(seed)
    walls_v, walls_h = carve_maze(cols, rows, seed)

    exit_col = rng.randrange(cols)
    walls_h[0][exit_col] = False

    start_cell = (exit_col, rows - 1)
    all_cells = [(x, y) for y in range(rows) for x in range(cols)]
    far_cells = [c for c in all_cells if abs(c[0] - start_cell[0]) + abs(c[1] - start_cell[1]) >= rows // 2 + cols // 2]
    red_cell = rng.choice(far_cells)

    free_for_green = [c for c in all_cells if c != red_cell and c != start_cell]
    green_cells = rng.sample(free_for_green, k=min(3, len(free_for_green)))

    sx, sy = cell_center(start_cell[0], start_cell[1], cols, rows)
    red_x, red_y = cell_center(red_cell[0], red_cell[1], cols, rows)

    maze_parts = []

    width = cols * CELL_SIZE
    height = rows * CELL_SIZE

    north_y = height / 2.0
    south_y = -height / 2.0
    west_x = -width / 2.0
    east_x = width / 2.0

    maze_parts.append(make_wall('wall_north', 0.0, north_y, width, WALL_THICKNESS))
    maze_parts.append(make_wall('wall_west', west_x, 0.0, WALL_THICKNESS, height))
    maze_parts.append(make_wall('wall_east', east_x, 0.0, WALL_THICKNESS, height))

    exit_x, _ = cell_center(exit_col, 0, cols, rows)
    left_len = exit_x - west_x - CELL_SIZE / 2.0
    right_len = east_x - exit_x - CELL_SIZE / 2.0

    if left_len > 0.2:
        maze_parts.append(make_wall('wall_south_left', (west_x + (exit_x - CELL_SIZE / 2.0)) / 2.0, south_y, left_len, WALL_THICKNESS))
    if right_len > 0.2:
        maze_parts.append(make_wall('wall_south_right', ((exit_x + CELL_SIZE / 2.0) + east_x) / 2.0, south_y, right_len, WALL_THICKNESS))

    for y in range(rows):
        for x in range(cols + 1):
            if walls_v[y][x]:
                wx = -width / 2.0 + x * CELL_SIZE
                wy = -height / 2.0 + y * CELL_SIZE + CELL_SIZE / 2.0
                maze_parts.append(make_wall(f'v_{x}_{y}', wx, wy, WALL_THICKNESS, CELL_SIZE))

    for y in range(rows + 1):
        for x in range(cols):
            if walls_h[y][x]:
                wx = -width / 2.0 + x * CELL_SIZE + CELL_SIZE / 2.0
                wy = -height / 2.0 + y * CELL_SIZE
                maze_parts.append(make_wall(f'h_{x}_{y}', wx, wy, CELL_SIZE, WALL_THICKNESS))

    green_models = []
    for i, (gx, gy) in enumerate(green_cells, start=1):
        bx, by = cell_center(gx, gy, cols, rows)
        green_models.append(make_ball(f'green_ball_{i}', bx, by, 'green'))

    world = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="random_maze_world">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <gravity>0 0 -9.8</gravity>

    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.95 0.95 0.95 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -1.0</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
          <material>
            <ambient>0.85 0.85 0.85 1</ambient>
            <diffuse>0.90 0.90 0.90 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <model name="maze_walls">
      <static>true</static>
      <link name="walls_link">
        {' '.join(maze_parts)}
      </link>
    </model>

    {make_ball('red_ball', red_x, red_y, 'red')}
    {' '.join(green_models)}

    <model name="maze_robot">
      <pose>{sx:.3f} {sy:.3f} 0.12 0 0 1.5707963</pose>

      <link name="base_link">
        <inertial>
          <mass>8.0</mass>
          <inertia>
            <ixx>0.12</ixx><iyy>0.12</iyy><izz>0.18</izz>
            <ixy>0.0</ixy><ixz>0.0</ixz><iyz>0.0</iyz>
          </inertia>
        </inertial>
        <collision name="base_collision">
          <pose>0 0 0.09 0 0 0</pose>
          <geometry><cylinder><radius>0.22</radius><length>0.18</length></cylinder></geometry>
        </collision>
        <visual name="base_visual">
          <pose>0 0 0.09 0 0 0</pose>
          <geometry><cylinder><radius>0.22</radius><length>0.18</length></cylinder></geometry>
          <material>
            <ambient>0.1 0.1 0.8 1</ambient>
            <diffuse>0.2 0.2 0.9 1</diffuse>
          </material>
        </visual>
      </link>

      <link name="left_wheel">
        <pose>0 0.18 0.08 1.5707963 0 0</pose>
        <inertial><mass>0.5</mass><inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="collision">
          <geometry><cylinder><radius>0.08</radius><length>0.05</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>0.08</radius><length>0.05</length></cylinder></geometry>
        </visual>
      </link>

      <link name="right_wheel">
        <pose>0 -0.18 0.08 1.5707963 0 0</pose>
        <inertial><mass>0.5</mass><inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="collision">
          <geometry><cylinder><radius>0.08</radius><length>0.05</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>0.08</radius><length>0.05</length></cylinder></geometry>
        </visual>
      </link>

      <joint name="left_wheel_joint" type="revolute">
        <parent>base_link</parent><child>left_wheel</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>
      <joint name="right_wheel_joint" type="revolute">
        <parent>base_link</parent><child>right_wheel</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>

      <link name="caster">
        <pose>-0.16 0 0.04 0 0 0</pose>
        <collision name="collision"><geometry><sphere><radius>0.04</radius></sphere></geometry></collision>
        <visual name="visual"><geometry><sphere><radius>0.04</radius></sphere></geometry></visual>
      </link>
      <joint name="caster_joint" type="fixed">
        <parent>base_link</parent><child>caster</child>
      </joint>

      <link name="camera_link">
        <pose>0.18 0 0.28 0 0 0</pose>
        <sensor name="camera_sensor" type="camera">
          <always_on>true</always_on>
          <update_rate>15</update_rate>
          <topic>/camera</topic>
          <camera>
            <horizontal_fov>1.047</horizontal_fov>
            <image><width>640</width><height>480</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>30</far></clip>
          </camera>
        </sensor>
      </link>
      <joint name="camera_joint" type="fixed">
        <parent>base_link</parent><child>camera_link</child>
      </joint>

      <link name="lidar_link">
        <pose>0.12 0 0.22 0 0 0</pose>
        <sensor name="lidar_sensor" type="gpu_lidar">
          <always_on>true</always_on>
          <update_rate>10</update_rate>
          <topic>/scan</topic>
          <lidar>
            <scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
            <range><min>0.08</min><max>12.0</max><resolution>0.01</resolution></range>
          </lidar>
        </sensor>
      </link>
      <joint name="lidar_joint" type="fixed">
        <parent>base_link</parent><child>lidar_link</child>
      </joint>

      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint>
        <right_joint>right_wheel_joint</right_joint>
        <wheel_separation>0.36</wheel_separation>
        <wheel_radius>0.08</wheel_radius>
        <topic>/cmd_vel</topic>
        <odom_topic>/odom</odom_topic>
        <frame_id>odom</frame_id>
        <child_frame_id>base_link</child_frame_id>
        <odom_publish_frequency>30</odom_publish_frequency>
        <max_linear_velocity>0.8</max_linear_velocity>
        <max_angular_velocity>1.5</max_angular_velocity>
      </plugin>
    </model>
  </world>
</sdf>
"""
    return world


def write_world(output_path, seed=42, cols=6, rows=6):
    text = build_world(seed=seed, cols=cols, rows=rows)
    Path(output_path).write_text(text, encoding='utf-8')


def main():
    seed = int(os.environ.get('MAZE_SEED', '42'))
    cols = int(os.environ.get('MAZE_COLS', '6'))
    rows = int(os.environ.get('MAZE_ROWS', '6'))
    out = os.environ.get('MAZE_OUTPUT', 'worlds/random_maze.sdf')
    write_world(out, seed=seed, cols=cols, rows=rows)
    print(f'Generated {out} with seed={seed}, size={cols}x{rows}')


if __name__ == '__main__':
    main()