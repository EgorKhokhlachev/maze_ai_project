

import math
import json
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String


class State:
    WAIT_SENSORS = 'WAIT_SENSORS'
    SAFE_DRIVE = 'SAFE_DRIVE'
    EXPLORE = 'EXPLORE'
    APPROACH_RED = 'APPROACH_RED'
    BACKUP_RED = 'BACKUP_RED'
    WAIT_EXIT_PLAN = 'WAIT_EXIT_PLAN'
    NAVIGATE_EXIT = 'NAVIGATE_EXIT'
    EXIT_FALLBACK = 'EXIT_FALLBACK'
    UNSTUCK = 'UNSTUCK'
    DONE = 'DONE'


class WFSub:
    FIND_WALL = 'FIND_WALL'
    TURN_RIGHT = 'TURN_RIGHT'
    FOLLOW = 'FOLLOW'


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')

        # ============= ПАРАМЕТРЫ =============
        self.v_max = float(self.declare_parameter('v_max', 0.18).value)
        self.w_max = float(self.declare_parameter('w_max', 0.9).value)
        self.d_front_stop = float(self.declare_parameter('d_front_stop', 0.45).value)
        self.d_wall = float(self.declare_parameter('d_wall', 0.55).value)
        self.d_follow_target = float(self.declare_parameter('d_follow_target', 0.45).value)
        self.d_side_emergency = float(self.declare_parameter('d_side_emergency', 0.22).value)
        # Триггер достижения красного шара — ТОЛЬКО по площади бокса.
        # 0.08 ~ бокс занимает ~8% кадра, что соответствует ~0.4 м до шара 0.25 м.
        self.red_stop_area = float(self.declare_parameter('red_stop_area', 0.05).value)
        # Минимальный area_norm для ВХОДА в APPROACH_RED (против фейковых флагов)
        self.red_min_enter_area = float(
            self.declare_parameter('red_min_enter_area', 0.001).value)
        # Минимальное число подряд "видим красный" тиков для входа в APPROACH_RED.
        self.red_confirm_ticks = int(self.declare_parameter('red_confirm_ticks', 5).value)
        # Общий таймаут навигации по A* пути
        self.navigate_timeout = float(self.declare_parameter('navigate_timeout', 90.0).value)
        # Минимальное расстояние от старта, после которого EXIT_FALLBACK
        # начинает проверять "близко к старту -> DONE".
        self.exit_min_travel = float(self.declare_parameter('exit_min_travel', 1.5).value)
        self.exit_tolerance = float(self.declare_parameter('exit_tolerance', 0.6).value)
        self.sensor_timeout = float(self.declare_parameter('sensor_timeout', 5.0).value)
        self.plan_timeout = float(self.declare_parameter('plan_timeout', 8.0).value)

        self.sec_front = math.radians(30.0)
        self.sec_side = math.radians(25.0)

        # ============= СОСТОЯНИЕ =============
        self.state = State.WAIT_SENSORS
        self.state_t0 = None
        self.wf_sub = WFSub.FIND_WALL
        self.node_start_t = None

        self.red_detected = False
        self.red_angle = 0.0
        self.red_area = 0.0
        self.red_confirm_count = 0
        self.red_last_seen_t = 0.0

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.odom_received = False
        self.last_odom_t = 0.0

        self.scan_ranges = []
        self.scan_angle_min = -math.pi
        self.scan_angle_inc = (2.0 * math.pi) / 360.0
        self.scan_range_max = 12.0
        self.scan_received = False
        self.last_scan_t = 0.0

        self.start_x = None
        self.start_y = None
        self.travel_distance = 0.0
        self.prev_x = None
        self.prev_y = None

        # Запомненная позиция красного шара (где остановились)
        self.red_world_x = None
        self.red_world_y = None

        self.path = []
        self.path_idx = 0
        self.last_plan_request = 0.0
        self.backup_t0 = None

        # Stuck-детектор
        self.stuck_t = None
        self.stuck_x = None
        self.stuck_y = None
        self.last_v_command = 0.0

        self.debug_t = 0.0
        self.diag_t = 0.0
        self.red_log_t = 0.0

        # ============= ПОДПИСКИ =============
        self.create_subscription(Bool, '/vision/red_detected',
                                 lambda m: setattr(self, 'red_detected', m.data), 10)
        self.create_subscription(Float32, '/vision/red_angle',
                                 lambda m: setattr(self, 'red_angle', m.data), 10)
        self.create_subscription(Float32, '/vision/red_area_norm',
                                 lambda m: setattr(self, 'red_area', m.data), 10)

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(String, '/planner/path_chosen', self.path_cb, 10)
        self.create_subscription(String, '/planner/status', self.status_cb, 10)

        # ============= ПАБЛИШЕРЫ =============
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_plan_req = self.create_publisher(String, '/planner/request', 10)
        self.pub_event = self.create_publisher(String, '/mission/event', 10)
        self.pub_status = self.create_publisher(String, '/mission/status', 10)
        self.pub_debug = self.create_publisher(String, '/mission/debug', 10)

        self.create_timer(0.05, self.step)
        self.get_logger().info('Mission node v7 started.')
        # Для отслеживания залипания в NAVIGATE_EXIT
        self.nav_last_pos_t = None
        self.nav_last_x = 0.0
        self.nav_last_y = 0.0
        # Счётчик "видим красный без area" — для детекции бага vision_node
        self.red_no_area_count = 0

    # ---------- CALLBACKS ----------
    def odom_cb(self, msg: Odometry):
        nx = msg.pose.pose.position.x
        ny = msg.pose.pose.position.y
        if self.prev_x is not None:
            self.travel_distance += math.hypot(nx - self.prev_x, ny - self.prev_y)
        self.prev_x = nx
        self.prev_y = ny
        self.robot_x = nx
        self.robot_y = ny
        self.robot_yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.last_odom_t = self.now()
        if not self.odom_received:
            self.odom_received = True
            self.start_x = self.robot_x
            self.start_y = self.robot_y
            self.get_logger().info(
                f'>>> /odom RECEIVED. start=({self.start_x:.2f},{self.start_y:.2f}) '
                f'yaw={math.degrees(self.robot_yaw):.0f}°')

    def scan_cb(self, msg: LaserScan):
        self.scan_ranges = list(msg.ranges)
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment
        self.scan_range_max = msg.range_max if msg.range_max > 0.1 else 12.0
        self.last_scan_t = self.now()
        if not self.scan_received:
            self.scan_received = True
            n = len(self.scan_ranges)
            self.get_logger().info(
                f'>>> /scan RECEIVED. n={n} amin={math.degrees(msg.angle_min):.1f}° '
                f'amax={math.degrees(msg.angle_max):.1f}° rmax={self.scan_range_max:.1f}')

    def path_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            chosen = data.get('chosen_exit', '')
            info = data.get('all_paths', {}).get(chosen, {})
            self.path = info.get('path', [])
            self.path_idx = 0
            self.get_logger().info(f'Path received: {len(self.path)} points')
        except Exception as e:
            self.get_logger().warn(f'path parse: {e}')

    def status_cb(self, msg: String):
        self.get_logger().info(f'planner status: {msg.data}')
        if 'PATH_FOUND:exit' in msg.data and self.state == State.WAIT_EXIT_PLAN:
            self.change_state(State.NAVIGATE_EXIT)

    # ---------- УТИЛИТЫ ----------
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def change_state(self, new):
        if new != self.state:
            self.get_logger().info(
                f'STATE: {self.state} -> {new} (travel={self.travel_distance:.2f}m)')
            self.state = new
            self.state_t0 = self.now()
            # Сбрасываем подсостояние wall-follower при выходе из EXPLORE
            self.wf_sub = WFSub.FIND_WALL
            self.pub_status.publish(String(data=new))

    def drive(self, v, w):
        v = max(-self.v_max, min(self.v_max, float(v)))
        w = max(-self.w_max, min(self.w_max, float(w)))
        self.last_v_command = v
        t = Twist()
        t.linear.x = v
        t.angular.z = w
        self.pub_cmd.publish(t)

    def stop(self):
        self.drive(0.0, 0.0)

    def range_sector(self, center_rad, half_width_rad, default=10.0):
        if not self.scan_ranges:
            return default
        n = len(self.scan_ranges)
        idx_c = int(round((center_rad - self.scan_angle_min) / self.scan_angle_inc))
        win = max(1, int(half_width_rad / self.scan_angle_inc))
        finite_vals = []
        inf_count = 0
        for d in range(-win, win + 1):
            r = self.scan_ranges[(idx_c + d) % n]
            if math.isnan(r):
                continue
            if math.isinf(r):
                inf_count += 1
                continue
            if r > 0.05:
                finite_vals.append(r)
        if finite_vals:
            return min(finite_vals)
        if inf_count > 0:
            return self.scan_range_max
        return default

    def request_plan(self, mode):
        if self.now() - self.last_plan_request < 2.0:
            return
        self.pub_plan_req.publish(String(data=mode))
        self.last_plan_request = self.now()
        self.get_logger().info(f'request_plan({mode}) sent')

    def dist_to(self, tx, ty):
        if tx is None or ty is None:
            return float('inf')
        return math.hypot(tx - self.robot_x, ty - self.robot_y)

    def check_stuck(self):
        if self.last_v_command < 0.05:
            self.stuck_t = None
            return False
        t = self.now()
        if self.stuck_t is None:
            self.stuck_t = t
            self.stuck_x = self.robot_x
            self.stuck_y = self.robot_y
            return False
        if t - self.stuck_t < 4.0:
            return False
        d = math.hypot(self.robot_x - self.stuck_x, self.robot_y - self.stuck_y)
        self.stuck_t = t
        self.stuck_x = self.robot_x
        self.stuck_y = self.robot_y
        return d < 0.05

    def publish_diagnostics(self):
        t = self.now()
        if t - self.diag_t < 1.0:
            return
        self.diag_t = t
        # Укороченный DIAG чтобы не обрезался консолью
        front = self.range_sector(0.0, self.sec_front) if self.scan_ranges else -1.0
        msg = (f'st={self.state} pos=({self.robot_x:.2f},{self.robot_y:.2f}) '
               f'tr={self.travel_distance:.2f} red={int(self.red_detected)} '
               f'ar={self.red_area:.3f} ang={self.red_angle:.2f} '
               f'fr={front:.2f}')
        self.pub_debug.publish(String(data=msg))
        self.get_logger().info(msg)

    # ---------- ПОВЕДЕНИЯ ----------
    def behavior_wait_sensors(self):
        self.stop()
        t_in = self.now() - (self.state_t0 or self.now())
        if self.odom_received and self.scan_received:
            self.change_state(State.EXPLORE)
            return
        if t_in > self.sensor_timeout:
            self.get_logger().warn(
                f'Sensors not ready in {self.sensor_timeout}s -> SAFE_DRIVE')
            self.change_state(State.SAFE_DRIVE)

    def behavior_safe_drive(self):
        t_in = self.now() - (self.state_t0 or self.now())
        phase = (t_in % 4.0)
        if phase < 3.0:
            self.drive(0.10, 0.0)
        else:
            self.drive(0.0, 0.5)
        if self.odom_received and self.scan_received:
            self.change_state(State.EXPLORE)

    def behavior_wall_follow_left(self):
        front = self.range_sector(0.0, self.sec_front)
        left = self.range_sector(math.radians(90), self.sec_side)
        right = self.range_sector(math.radians(-90), self.sec_side)
        fl = self.range_sector(math.radians(45), self.sec_side)
        fr = self.range_sector(math.radians(-45), self.sec_side)

        if right < self.d_side_emergency:
            self.drive(0.04, 0.6)
            return

        wall_in_front = front < self.d_front_stop
        wall_at_fl = fl < self.d_wall * 0.9
        wall_on_left = left < self.d_wall

        if wall_in_front or wall_at_fl:
            self.wf_sub = WFSub.TURN_RIGHT
            self.drive(0.0, -self.w_max)
            return
        if wall_on_left:
            self.wf_sub = WFSub.FOLLOW
            err = left - self.d_follow_target
            w = max(-0.6, min(0.6, 1.2 * err))
            v = self.v_max if front > 0.7 else self.v_max * 0.5
            self.drive(v, w)
            return
        self.wf_sub = WFSub.FIND_WALL
        v = self.v_max if front > 0.9 else self.v_max * 0.5
        self.drive(v, 0.0)

    def behavior_approach_red(self):
        # Подробный лог каждые 0.3 сек
        t = self.now()
        front = self.range_sector(0.0, self.sec_front)
        left = self.range_sector(math.radians(45), self.sec_side)
        right = self.range_sector(math.radians(-45), self.sec_side)
        if t - self.red_log_t > 0.3:
            self.red_log_t = t
            self.get_logger().info(
                f'[APP] red={self.red_detected} ang={self.red_angle:.2f} '
                f'ar={self.red_area:.3f} fr={front:.2f} l={left:.2f} r={right:.2f}')

        # Если потеряли красный — крутимся максимум 1.5 с, потом обратно в EXPLORE
        if not self.red_detected:
            t_lost = self.now() - self.red_last_seen_t
            if t_lost > 1.5:
                self.get_logger().info('RED lost -> EXPLORE')
                self.red_confirm_count = 0
                self.change_state(State.EXPLORE)
                return
            self.drive(0.0, 0.4)
            return

        self.red_last_seen_t = self.now()

        # Триггер по площади
        if self.red_area >= self.red_stop_area:
            self.stop()
            self.red_world_x = self.robot_x
            self.red_world_y = self.robot_y
            self.pub_event.publish(String(data='RED_FOUND'))
            self.get_logger().info(
                f'RED reached at pos=({self.robot_x:.2f},{self.robot_y:.2f}) '
                f'area={self.red_area:.3f}')
            self.backup_t0 = self.now()
            self.change_state(State.BACKUP_RED)
            return

        # Если area всё время 0 — возможно, vision флагнул ложно по шуму.
        # Раньше мы считали это достижением при front<0.4 — ошибочно.
        # Теперь: выходим обратно в EXPLORE.
        if self.red_area < self.red_min_enter_area:
            self.red_no_area_count += 1
        else:
            self.red_no_area_count = 0
        if self.red_no_area_count > 40:
            self.get_logger().warn(
                f'RED area too small ({self.red_area:.4f}) too long -> EXPLORE')
            self.red_confirm_count = 0
            self.red_no_area_count = 0
            self.change_state(State.EXPLORE)
            return

        ang = self.red_angle

        # КЛЮЧЕВАЯ ПРАВКА: если стена впереди — крутимся, чтобы её обойти,
        # вместо того чтобы стоять (v=0, w≈0).
        if front < self.d_front_stop:
            # Выбираем направление поворота:
            #  - если угол к шару значимый — поворачиваем в его сторону
            #  - иначе пробуем сторону, где больше места
            if abs(ang) > 0.15:
                w = self.w_max if ang > 0 else -self.w_max
            else:
                w = self.w_max if left > right else -self.w_max
            self.drive(0.0, w)
            return

        # Нормальное приближение
        w = max(-self.w_max, min(self.w_max, 1.4 * ang))
        v_scale = max(0.0, 1.0 - abs(ang) / 0.7)
        v = self.v_max * 0.8 * v_scale
        if front < self.d_front_stop + 0.15:
            v = min(v, 0.06)
        # Гарантируем минимальную линейную скорость, если угол маленький
        if abs(ang) < 0.15 and v < 0.04:
            v = 0.06
        self.drive(v, w)

    def behavior_backup_red(self):
        # Отъезжаем 1.5 секунды (раньше 0.8) — гарантирует ~15 см отступа
        if self.backup_t0 is None or self.now() - self.backup_t0 > 1.5:
            self.stop()
            self.pub_event.publish(
                String(data=f'EXIT_ESTIMATE:{self.start_x:.2f}:{self.start_y:.2f}'))
            self.request_plan('exit')
            self.change_state(State.WAIT_EXIT_PLAN)
            return
        self.drive(-0.10, 0.0)

    def behavior_wait_exit_plan(self):
        self.stop()
        t_in = self.now() - (self.state_t0 or self.now())
        # Повторно запрашиваем план каждые 2 секунды
        if t_in > 2.0 and (self.now() - self.last_plan_request) > 1.8:
            self.request_plan('exit')
        if t_in > self.plan_timeout:
            self.get_logger().warn('Planner timeout -> EXIT_FALLBACK')
            self.change_state(State.EXIT_FALLBACK)

    def behavior_follow_path(self):
        # Общий таймаут навигации по пути
        t_in = self.now() - (self.state_t0 or self.now())
        if t_in > self.navigate_timeout:
            self.get_logger().warn(
                f'NAVIGATE_EXIT timeout ({self.navigate_timeout}s) -> EXIT_FALLBACK')
            self.change_state(State.EXIT_FALLBACK)
            return

        # Детектор "залипания": если позиция не меняется >3 сек — фоллбек
        t = self.now()
        if self.nav_last_pos_t is None:
            self.nav_last_pos_t = t
            self.nav_last_x = self.robot_x
            self.nav_last_y = self.robot_y
        else:
            moved = math.hypot(self.robot_x - self.nav_last_x,
                               self.robot_y - self.nav_last_y)
            if moved > 0.05:
                self.nav_last_pos_t = t
                self.nav_last_x = self.robot_x
                self.nav_last_y = self.robot_y
            elif (t - self.nav_last_pos_t) > 3.0:
                self.get_logger().warn(
                    'NAVIGATE_EXIT stuck (no motion 3s) -> EXIT_FALLBACK')
                self.nav_last_pos_t = None
                self.change_state(State.EXIT_FALLBACK)
                return

        if not self.path or self.path_idx >= len(self.path):
            self.stop()
            if self.dist_to(self.start_x, self.start_y) < self.exit_tolerance \
                    and self.travel_distance > self.exit_min_travel:
                self.change_state(State.DONE)
            else:
                self.change_state(State.EXIT_FALLBACK)
            return

        tx, ty = self.path[self.path_idx]
        d = self.dist_to(tx, ty)
        if d < 0.25:
            self.path_idx += 1
            return

        ang = wrap_angle(math.atan2(ty - self.robot_y, tx - self.robot_x) - self.robot_yaw)
        front = self.range_sector(0.0, self.sec_front)
        left = self.range_sector(math.radians(45), self.sec_side)
        right = self.range_sector(math.radians(-45), self.sec_side)

        # Стена впереди — НЕ стоим в stop()+request_plan,
        # а объезжаем (поворот в сторону большего свободного пространства).
        if front < self.d_front_stop:
            w = self.w_max if left > right else -self.w_max
            self.drive(0.0, w)
            return

        if abs(ang) > 0.5:
            self.drive(0.0, max(-self.w_max, min(self.w_max, 1.4 * ang)))
        else:
            v = min(self.v_max, 0.08 + 0.25 * d)
            w = max(-self.w_max, min(self.w_max, 1.2 * ang))
            if front < 0.6:
                v = min(v, 0.08)
            self.drive(v, w)

    def behavior_exit_fallback(self):
        # КЛЮЧЕВАЯ ПРАВКА: НЕ проверяем близость к старту, пока не отъехали
        # минимум exit_min_travel метров. Иначе срабатывает мгновенно.
        if self.dist_to(self.start_x, self.start_y) < self.exit_tolerance \
                and self.travel_distance > (self.exit_min_travel * 2 + self.exit_min_travel):
            # Учитываем что в EXPLORE робот мог наездить много, поэтому
            # требуем чтобы суммарный пробег был большим И мы вернулись близко
            self.stop()
            self.change_state(State.DONE)
            return

        front = self.range_sector(0.0, self.sec_front)
        right = self.range_sector(math.radians(-90), self.sec_side)
        fr = self.range_sector(math.radians(-45), self.sec_side)
        left = self.range_sector(math.radians(90), self.sec_side)

        if left < self.d_side_emergency:
            self.drive(0.04, -0.6)
            return
        if front < self.d_front_stop or fr < self.d_wall * 0.9:
            self.drive(0.0, self.w_max)
            return
        if right < self.d_wall:
            err = self.d_follow_target - right
            w = max(-0.6, min(0.6, 1.2 * err))
            v = self.v_max if front > 0.7 else self.v_max * 0.5
            self.drive(v, w)
            return
        v = self.v_max if front > 0.9 else self.v_max * 0.5
        self.drive(v, 0.0)

    def behavior_unstuck(self):
        t_in = self.now() - (self.state_t0 or self.now())
        if t_in < 1.0:
            self.drive(-0.12, 0.0)
        elif t_in < 2.2:
            self.drive(0.0, -self.w_max)
        else:
            self.stuck_t = None
            self.change_state(State.EXPLORE)

    # ---------- ОСНОВНОЙ ЦИКЛ ----------
    def step(self):
        if self.node_start_t is None:
            self.node_start_t = self.now()
            self.state_t0 = self.now()

        self.publish_diagnostics()

        if not self.odom_received:
            self.stop()
            self.behavior_wait_sensors()
            return

        # Контроль "тишины" сенсоров после старта
        if self.odom_received and self.scan_received:
            if (self.now() - self.last_odom_t) > 3.0 or (self.now() - self.last_scan_t) > 3.0:
                self.get_logger().warn('Sensors lost! -> WAIT_SENSORS')
                self.odom_received = False
                self.scan_received = False
                self.change_state(State.WAIT_SENSORS)
                return

        # Триггер красного шара с ПОДТВЕРЖДЕНИЕМ по площади.
        # ВАЖНО: не входим в APPROACH_RED если vision флаг True, но area≈0 —
        # это обычно ложные срабатывания на шум/блики.
        if self.state == State.EXPLORE:
            if self.red_detected and self.red_area >= self.red_min_enter_area:
                self.red_confirm_count += 1
                if self.red_confirm_count >= self.red_confirm_ticks:
                    self.red_last_seen_t = self.now()
                    self.change_state(State.APPROACH_RED)
                    return
            else:
                self.red_confirm_count = 0

        # Stuck-детектор
        moving = (State.EXPLORE, State.APPROACH_RED,
                  State.NAVIGATE_EXIT, State.EXIT_FALLBACK)
        if self.state in moving and self.check_stuck():
            self.get_logger().warn('STUCK detected')
            self.change_state(State.UNSTUCK)
            return

        if self.state == State.WAIT_SENSORS:
            self.behavior_wait_sensors()
        elif self.state == State.SAFE_DRIVE:
            self.behavior_safe_drive()
        elif self.state == State.EXPLORE:
            self.behavior_wall_follow_left()
        elif self.state == State.APPROACH_RED:
            self.behavior_approach_red()
        elif self.state == State.BACKUP_RED:
            self.behavior_backup_red()
        elif self.state == State.WAIT_EXIT_PLAN:
            self.behavior_wait_exit_plan()
        elif self.state == State.NAVIGATE_EXIT:
            self.behavior_follow_path()
        elif self.state == State.EXIT_FALLBACK:
            self.behavior_exit_fallback()
        elif self.state == State.UNSTUCK:
            self.behavior_unstuck()
        elif self.state == State.DONE:
            self.stop()


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()