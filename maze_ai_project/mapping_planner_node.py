
import json
import math
import heapq
from collections import deque

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


RES = 0.20
X_MIN, X_MAX = -12.5, 12.5
Y_MIN, Y_MAX = -12.5, 12.5
W = int((X_MAX - X_MIN) / RES) + 1
H = int((Y_MAX - Y_MIN) / RES) + 1

INFLATION_CELLS = 2  # применяется ТОЛЬКО при планировании


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def world_to_grid(x, y):
    gx = int(round((x - X_MIN) / RES))
    gy = int(round((y - Y_MIN) / RES))
    return clamp(gx, 0, W - 1), clamp(gy, 0, H - 1)


def grid_to_world(gx, gy):
    return [X_MIN + gx * RES, Y_MIN + gy * RES]


def heuristic(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def inflate(grid):
    """Делает инфляцию занятых клеток в новую сетку (не модифицирует исходную)."""
    out = [row[:] for row in grid]
    occ = [(x, y) for y in range(H) for x in range(W) if grid[y][x] > 50]
    for ox, oy in occ:
        for dy in range(-INFLATION_CELLS, INFLATION_CELLS + 1):
            for dx in range(-INFLATION_CELLS, INFLATION_CELLS + 1):
                nx, ny = ox + dx, oy + dy
                if 0 <= nx < W and 0 <= ny < H:
                    out[ny][nx] = max(out[ny][nx], 100)
    return out


def nearest_free(grid, start):
    """BFS поиск ближайшей свободной клетки (для случая, когда start в инфляции)."""
    if grid[start[1]][start[0]] <= 50:
        return start
    q = deque([start])
    seen = {start}
    while q:
        x, y = q.popleft()
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)]:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < W and 0 <= ny < H) or (nx, ny) in seen:
                continue
            seen.add((nx, ny))
            if grid[ny][nx] <= 50 and grid[ny][nx] != -1:
                return (nx, ny)
            q.append((nx, ny))
            if len(seen) > 2000:
                return None
    return None


def astar(grid, start, goal):
    nbrs = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    open_heap = [(0.0, start)]
    came = {}
    g = {start: 0.0}
    closed = set()

    while open_heap:
        _, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return path
        for dx, dy, cost in nbrs:
            nx, ny = cur[0] + dx, cur[1] + dy
            if not (0 <= nx < W and 0 <= ny < H):
                continue
            if grid[ny][nx] > 50:
                continue
            if dx != 0 and dy != 0:
                if grid[cur[1]][nx] > 50 or grid[ny][cur[0]] > 50:
                    continue
            nxt = (nx, ny)
            ng = g[cur] + cost
            if ng < g.get(nxt, float('inf')):
                g[nxt] = ng
                came[nxt] = cur
                heapq.heappush(open_heap, (ng + heuristic(nxt, goal), nxt))
    return []


def smooth_path(grid, path):
    """Line-of-sight shortcut, чтобы убрать «зубцы» от A*."""
    if len(path) < 3:
        return path
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            if los(grid, path[i], path[j]):
                break
            j -= 1
        out.append(path[j])
        i = j
    return out


def los(grid, a, b):
    """Bresenham line-of-sight."""
    x0, y0 = a; x1, y1 = b
    dx = abs(x1 - x0); dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1; sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        if grid[y][x] > 50:
            return False
        if (x, y) == (x1, y1):
            return True
        e2 = 2 * err
        if e2 > -dy:
            err -= dy; x += sx
        if e2 < dx:
            err += dx; y += sy


class MappingPlannerNode(Node):
    def __init__(self):
        super().__init__('mapping_planner_node')

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        self.scan_ranges = []
        self.scan_angle_min = -math.pi
        self.scan_angle_inc = (2.0 * math.pi) / 360.0

        self.grid = [[-1 for _ in range(W)] for _ in range(H)]
        self.red_found = False
        self.exit_goal = None
        self.last_frontier = None

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(String, '/planner/request', self.request_cb, 10)
        self.create_subscription(String, '/mission/event', self.event_cb, 10)

        self.pub_path = self.create_publisher(String, '/planner/path_chosen', 10)
        self.pub_status = self.create_publisher(String, '/planner/status', 10)

        self.create_timer(0.25, self.mapping_step)
        self.get_logger().info('Planner (fixed) started.')

    def odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)

    def scan_cb(self, msg: LaserScan):
        self.scan_ranges = list(msg.ranges)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment

    def event_cb(self, msg: String):
        if msg.data.startswith('RED_FOUND'):
            self.red_found = True
        elif msg.data.startswith('EXIT_ESTIMATE:'):
            parts = msg.data.split(':')
            if len(parts) == 3:
                try:
                    self.exit_goal = (float(parts[1]), float(parts[2]))
                    self.get_logger().info(f'exit goal set: {self.exit_goal}')
                except ValueError:
                    pass

    def request_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == 'explore':
            self.plan_to_frontier()
        elif cmd == 'exit':
            self.plan_to_exit()

    def mapping_step(self):
        if not self.scan_ranges:
            return
        rgx, rgy = world_to_grid(self.robot_x, self.robot_y)
        self.grid[rgy][rgx] = 0
        n = len(self.scan_ranges)
        for i, r in enumerate(self.scan_ranges):
            if math.isinf(r) or math.isnan(r) or r < 0.05:
                continue
            # ВАЖНО: реальные параметры из сообщения
            ang = self.robot_yaw + self.scan_angle_min + i * self.scan_angle_inc
            steps = max(1, int(r / RES))
            for s in range(steps):
                t = s / steps
                fx = self.robot_x + t * r * math.cos(ang)
                fy = self.robot_y + t * r * math.sin(ang)
                fgx, fgy = world_to_grid(fx, fy)
                if self.grid[fgy][fgx] == -1:
                    self.grid[fgy][fgx] = 0
            hit_x = self.robot_x + r * math.cos(ang)
            hit_y = self.robot_y + r * math.sin(ang)
            hgx, hgy = world_to_grid(hit_x, hit_y)
            self.grid[hgy][hgx] = 100

    def frontier_cells(self):
        out = []
        for y in range(1, H - 1):
            for x in range(1, W - 1):
                if self.grid[y][x] != 0:
                    continue
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        if self.grid[y + dy][x + dx] == -1:
                            out.append((x, y))
                            break
                    else:
                        continue
                    break
        return out

    def pick_frontier(self, inflated):
        rg = world_to_grid(self.robot_x, self.robot_y)
        fronts = self.frontier_cells()
        if not fronts:
            return None
        fronts.sort(key=lambda c: heuristic(rg, c))
        for f in fronts[:80]:
            if inflated[f[1]][f[0]] > 50:
                continue
            if self.last_frontier and heuristic(f, self.last_frontier) < 2:
                continue
            return f
        return None

    def publish_path(self, name, grid_path):
        smoothed = smooth_path(self.grid_for_plan_cached, grid_path) if grid_path else grid_path
        world_path = [grid_to_world(x, y) for x, y in smoothed]
        payload = {'chosen_exit': name,
                   'all_paths': {name: {'length_m': round(max(0.0, (len(smoothed) - 1) * RES), 2),
                                        'path': world_path}}}
        self.pub_path.publish(String(data=json.dumps(payload)))
        self.pub_status.publish(String(data=f'PATH_FOUND:{name}'))

    def plan_common(self, goal_world, name):
        inflated = inflate(self.grid)
        self.grid_for_plan_cached = inflated
        start = world_to_grid(self.robot_x, self.robot_y)
        if inflated[start[1]][start[0]] > 50:
            nf = nearest_free(inflated, start)
            if nf is None:
                self.pub_status.publish(String(data='NO_START_FREE'))
                return
            start = nf
        goal = world_to_grid(goal_world[0], goal_world[1])
        if inflated[goal[1]][goal[0]] > 50:
            nf = nearest_free(inflated, goal)
            if nf is None:
                self.pub_status.publish(String(data='NO_GOAL_FREE'))
                return
            goal = nf
        path = astar(inflated, start, goal)
        if not path:
            self.pub_status.publish(String(data='NO_PATH'))
            return
        self.publish_path(name, path)

    def plan_to_frontier(self):
        inflated = inflate(self.grid)
        self.grid_for_plan_cached = inflated
        start = world_to_grid(self.robot_x, self.robot_y)
        if inflated[start[1]][start[0]] > 50:
            nf = nearest_free(inflated, start)
            if nf is None:
                self.pub_status.publish(String(data='NO_START_FREE'))
                return
            start = nf
        goal = self.pick_frontier(inflated)
        if goal is None:
            self.pub_status.publish(String(data='NO_FRONTIER'))
            return
        path = astar(inflated, start, goal)
        if not path:
            self.pub_status.publish(String(data='NO_PATH'))
            return
        self.last_frontier = goal
        self.publish_path('explore', path)

    def plan_to_exit(self):
        if self.exit_goal is None:
            self.pub_status.publish(String(data='NO_EXIT_ESTIMATE'))
            return
        self.plan_common(self.exit_goal, 'exit')


def main(args=None):
    rclpy.init(args=args)
    node = MappingPlannerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()