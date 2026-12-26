"""PX4 1.16 / ROS 2 Jazzy 教學。僅供隔離的 Gazebo X500 SITL 使用。
預設只讀。--publish-sitl 只發心跳及定點目標，切換模式和起降由操作者負責。
"""
import argparse
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                         VehicleLocalPosition, VehicleStatus)

ROOT = '/lab_x500/fmu/'
HOLD = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD


def output_topic(name, msg):
    version = getattr(msg, 'MESSAGE_VERSION', 0)
    return ROOT + 'out/' + name + (f'_v{version}' if version else '')


def hold_target(p, stamp):
    goal = TrajectorySetpoint(timestamp=stamp)
    goal.position = [p.x, p.y, p.z]
    goal.yaw = p.heading
    goal.velocity = [math.nan] * 3
    goal.acceleration = [math.nan] * 3
    goal.jerk = [math.nan] * 3
    goal.yawspeed = math.nan
    return goal


class Hover(Node):
    def __init__(self, publish=False):
        super().__init__('offboard_controller_node')
        self.publish = publish
        self.latest = {}
        self.phase = 'WAIT'
        self.last_info = -math.inf
        self.last_tick = None
        for name, msg in [('vehicle_status', VehicleStatus),
                          ('vehicle_local_position', VehicleLocalPosition)]:
            self.create_subscription(msg, output_topic(name, msg),
                                     lambda m, n=name: self.receive(n, m),
                                     qos_profile_sensor_data)
        if publish:
            self.heartbeat = self.create_publisher(
                OffboardControlMode, ROOT + 'in/offboard_control_mode', 1)
            self.target = self.create_publisher(
                TrajectorySetpoint, ROOT + 'in/trajectory_setpoint', 1)
        self.create_timer(0.05, self.step)

    def receive(self, name, msg):
        old = self.latest.get(name)
        if old and msg.timestamp <= old[0].timestamp:
            if msg.timestamp < old[0].timestamp and self.phase != 'WAIT':
                self.stop('時間倒退')
            return
        self.latest[name] = (msg, time.monotonic())

    def stop(self, reason):
        if self.phase != 'STOP':
            self.phase = 'STOP'
            self.get_logger().warning(f'{reason}。停止發送，請查看 SITL 模式與失聯保護。')

    def step(self):
        if self.phase == 'STOP':
            return
        now = time.monotonic()
        stamp = self.get_clock().now().nanoseconds // 1000
        if self.phase != 'WAIT' and now - self.last_tick > 0.25:
            return self.stop('控制迴圈延遲')
        self.last_tick = now
        s, ts = self.latest.get('vehicle_status', (None, 0))
        p, tp = self.latest.get('vehicle_local_position', (None, 0))
        # 僅適用於實時倍率約 1、XRCE 時間同步已收斂的教學環境。
        valid = (s and p and now - ts < 1.5 and now - tp < 0.30
                 and -50000 <= stamp - s.timestamp < 1500000
                 and -50000 <= stamp - p.timestamp_sample < 300000
                 and not s.failsafe and s.arming_state == VehicleStatus.ARMING_STATE_ARMED
                 and p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid
                 and p.heading_good_for_control
                 and all(map(math.isfinite, (p.x, p.y, p.z, p.heading, p.vx, p.vy, p.vz))))
        if now - self.last_info >= 1:
            self.last_info = now
            self.get_logger().info(
                f'{self.phase} publish={self.publish} nav={getattr(s, "nav_state", None)} '
                f'valid={bool(valid)} z={getattr(p, "z", None)}')
        if not self.publish:
            return
        if not valid:
            if self.phase != 'WAIT':
                self.stop('估計、解鎖狀態、時間或回授異常')
            return
        reset = (p.xy_reset_counter, p.z_reset_counter, p.heading_reset_counter)
        if self.phase == 'WAIT':
            if s.nav_state != HOLD or math.hypot(p.vx, p.vy, p.vz) > 0.2:
                return
            self.start = now
            self.reset = reset
            self.phase = 'PRIME'
        if self.reset != reset:
            return self.stop('EKF 座標重設')
        if self.phase in ('PRIME', 'READY'):
            if s.nav_state == HOLD:
                if now - self.start > 60:
                    return self.stop('等待切換逾時')
                if math.hypot(p.vx, p.vy, p.vz) > 0.3:
                    return self.stop('尚未穩定懸停')
                if self.phase == 'PRIME' and now - self.start >= 2:
                    self.phase = 'READY'
                    self.get_logger().info('READY，僅在 SITL 主控台執行 commander mode offboard')
            elif s.nav_state == OFFBOARD and self.phase == 'READY':
                self.goal = hold_target(p, stamp)
                self.phase = 'ACTIVE'
            else:
                return self.stop('非預期模式或過早切換')
        if self.phase == 'ACTIVE':
            if s.nav_state != OFFBOARD:
                return self.stop('已離開 Offboard')
            self.goal.timestamp = stamp
            self.target.publish(self.goal)
        self.heartbeat.publish(OffboardControlMode(timestamp=stamp, position=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--publish-sitl', action='store_true')
    args = parser.parse_args()
    if args.publish_sitl and os.environ.get('ROS_DOMAIN_ID') != '42':
        parser.error('本教學限定隔離的 ROS_DOMAIN_ID=42')
    rclpy.init(args=[])
    node = Hover(args.publish_sitl)
    try:
        while rclpy.ok() and node.phase != 'STOP':
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
