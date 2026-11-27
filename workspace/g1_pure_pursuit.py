#!/usr/bin/env python3
"""
Pure-pursuit path follower for the Unitree G1 (treated as a velocity-controlled base).

Subscribes:  /odom (nav_msgs/Odometry)  - pose from LIO (FAST-LIO2 / Point-LIO) or mocap
             /path (nav_msgs/Path)      - path in the SAME frame as /odom
Publishes:   /cmd_vel (geometry_msgs/Twist)

Demo mode (no planner needed):
  ros2 run ... g1_pure_pursuit.py --ros-args -p demo:=line     # 2 m straight ahead
  ros2 run ... g1_pure_pursuit.py --ros-args -p demo:=square   # 1.5 m square
"""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def densify(points, step=0.05):
    """Interpolate a sparse path so the lookahead search behaves smoothly."""
    if len(points) < 2:
        return list(points)
    out = []
    for (x0, y0), (x1, y1) in zip(points[:-1], points[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(d / step))
        for k in range(n):
            t = k / n
            out.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
    out.append(points[-1])
    return out


class G1PurePursuit(Node):
    def __init__(self):
        super().__init__('g1_pure_pursuit')
        p = self.declare_parameter
        self.lookahead = p('lookahead', 0.6).value          # m, keep >= 0.5 on a humanoid
        self.v_max = p('v_max', 0.3).value                  # m/s, start slow
        self.v_min = p('v_min', 0.08).value                 # m/s, beat the gait deadband
        self.w_max = p('w_max', 0.5).value                  # rad/s
        self.w_min = p('w_min', 0.2).value                  # rad/s, for rotate-in-place
        self.acc_v = p('acc_v', 0.3).value                  # m/s^2
        self.acc_w = p('acc_w', 0.8).value                  # rad/s^2
        self.goal_tol = p('goal_tol', 0.15).value           # m
        self.rotate_thresh = p('rotate_in_place_thresh', 0.7).value  # rad
        self.slow_radius = p('slow_radius', 0.8).value      # m, ramp down near goal
        self.odom_timeout = p('odom_timeout', 0.3).value    # s
        self.rate = p('rate', 20.0).value                   # Hz
        self.demo = p('demo', '').value                     # '', 'line', 'square'

        self.pose = None          # (x, y, yaw)
        self.frame = None
        self.last_odom = None
        self.path = []
        self.idx = 0
        self.goal_reached = False
        self.v_cmd = 0.0
        self.w_cmd = 0.0

        self.create_subscription(Odometry, '/g1_odometry_publisher/odom', self.on_odom, 10)
        self.create_subscription(Path, '/path', self.on_path, 1)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / self.rate, self.loop)
        self.get_logger().info('G1 pure pursuit ready')

    # ---------- inputs ----------
    def on_odom(self, msg):
        pp = msg.pose.pose
        self.pose = (pp.position.x, pp.position.y, yaw_from_quat(pp.orientation))
        self.frame = msg.header.frame_id
        self.last_odom = self.get_clock().now()
        if self.demo and not self.path:
            self.build_demo_path()

    def on_path(self, msg):
        if self.frame and msg.header.frame_id and msg.header.frame_id != self.frame:
            self.get_logger().warn(
                f'path frame "{msg.header.frame_id}" != odom frame "{self.frame}" - transform it first!')
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.set_path(pts)

    def set_path(self, pts):
        self.path = densify(pts)
        self.idx = 0
        self.goal_reached = False
        self.get_logger().info(f'new path with {len(self.path)} points')

    def build_demo_path(self):
        x0, y0, th = self.pose
        if self.demo == 'line':
            local = [(0.0, 0.0), (2.0, 0.0)]
        elif self.demo == 'square':
            s = 1.5
            local = [(0, 0), (s, 0), (s, s), (0, s), (0, 0)]
        else:
            return
        c, s_ = math.cos(th), math.sin(th)
        self.set_path([(x0 + c * lx - s_ * ly, y0 + s_ * lx + c * ly) for lx, ly in local])

    # ---------- output ----------
    def publish(self, v, w, immediate=False):
        dt = 1.0 / self.rate
        if immediate:
            self.v_cmd, self.w_cmd = v, w
        else:
            self.v_cmd += clamp(v - self.v_cmd, -self.acc_v * dt, self.acc_v * dt)
            self.w_cmd += clamp(w - self.w_cmd, -self.acc_w * dt, self.acc_w * dt)
        t = Twist()
        t.linear.x = self.v_cmd
        t.angular.z = self.w_cmd
        self.pub.publish(t)

    # ---------- control ----------
    def loop(self):
        now = self.get_clock().now()
        if self.pose is None or (now - self.last_odom).nanoseconds * 1e-9 > self.odom_timeout:
            self.publish(0.0, 0.0, immediate=True)   # lost localization -> stop
            return
        if not self.path or self.goal_reached:
            self.publish(0.0, 0.0)
            return

        x, y, yaw = self.pose

        # 1) progress: closest point, searched only forward (prevents jumping back on loops)
        best, best_d = self.idx, float('inf')
        for j in range(self.idx, min(self.idx + 60, len(self.path))):
            d = math.hypot(self.path[j][0] - x, self.path[j][1] - y)
            if d < best_d:
                best, best_d = j, d
        self.idx = best

        gx, gy = self.path[-1]
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal < self.goal_tol and self.idx >= len(self.path) - 5:
            self.goal_reached = True
            self.get_logger().info('goal reached')
            self.publish(0.0, 0.0)
            return

        # 2) lookahead point
        tx, ty = self.path[-1]
        for j in range(self.idx, len(self.path)):
            if math.hypot(self.path[j][0] - x, self.path[j][1] - y) >= self.lookahead:
                tx, ty = self.path[j]
                break

        # 3) into robot frame
        dx, dy = tx - x, ty - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        alpha = math.atan2(ly, lx)

        if abs(alpha) > self.rotate_thresh:
            # target is far to the side/behind: turn in place first
            v = 0.0
            w = clamp(1.5 * alpha, -self.w_max, self.w_max)
            if abs(w) < self.w_min:
                w = math.copysign(self.w_min, alpha)
        else:
            ld2 = max(lx * lx + ly * ly, 1e-6)
            k = 2.0 * ly / ld2                                  # pure-pursuit curvature
            v = self.v_max * min(1.0, dist_goal / self.slow_radius)
            v *= 1.0 / (1.0 + 1.5 * abs(k))                     # slow down in curves
            v = max(v, self.v_min)
            w = clamp(k * v, -self.w_max, self.w_max)

        self.publish(v, w)


def main():
    rclpy.init()
    node = G1PurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
