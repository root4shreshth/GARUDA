#!/usr/bin/env python3
"""
Stage 2 physics checks for GARUDA (build guide, Step 12), flown in Offboard mode.

  hover      hover at 10 m; hover thrust from PX4's estimator + motor outputs   target 40-60 %
  stability  20 m sideways step + 90 deg yaw step; peak tilt, settling, residual
             angular-rate RMS (sustained oscillation shows up here)            no oscillation
  thrust     1.5 s full collective thrust from a 20 m hover; T/W = -accel_z / g     target ~2.9 : 1
  --flight-time   hover until the battery failsafe switches PX4 to Return     target 15-18 min

Needs PX4 SITL (gz_garuda) + MicroXRCEAgent running. Run through scripts/check_stage2.sh.
"""
import argparse
import math
import re
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleAttitudeSetpoint,
                          VehicleCommand, VehicleLocalPosition, VehicleStatus, VehicleOdometry,
                          BatteryStatus, SensorCombined)

G = 9.81
PX4_BIN = '/home/garuda/PX4-Autopilot/build/px4_sitl_default/bin'
NAN = float('nan')


def px4_listener(topic):
    """Read one uORB message through the PX4 shell (for topics not bridged to ROS 2)."""
    try:
        out = subprocess.run([f'{PX4_BIN}/px4-listener', topic, '-n', '1'],
                             capture_output=True, text=True, timeout=10).stdout
    except Exception:
        return ''
    return out


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else NAN


def tilt_deg(q):
    w, x, y, z = q
    # angle between body z and world z
    c = 1.0 - 2.0 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Stage2Test(Node):
    def __init__(self, flight_time_mode):
        super().__init__('garuda_stage2_test')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.pub_traj = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.pub_att = self.create_publisher(VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint_v1', qos)
        self.pub_cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos, qos)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', self.on_status, qos)
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.on_odom, qos)
        self.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', self.on_batt, qos)
        self.create_subscription(SensorCombined, '/fmu/out/sensor_combined', self.on_imu, qos)
        self.imu_log = None   # list of (px4 time us, specific force z) while recording

        self.lpos = None
        self.status = None
        self.odom = None
        self.batt = None
        self.flight_time_mode = flight_time_mode

        self.sp = [0.0, 0.0, -10.0]
        self.yaw_sp = NAN
        self.attitude_mode = False
        self.att_q = [1.0, 0.0, 0.0, 0.0]
        self.results = {}
        self.streaming = True
        self.create_timer(0.05, self.stream)   # 20 Hz offboard heartbeat

    # ---------- subscriptions ----------
    def on_lpos(self, m): self.lpos = m
    def on_status(self, m): self.status = m
    def on_odom(self, m): self.odom = m
    def on_batt(self, m): self.batt = m

    def on_imu(self, m):
        if self.imu_log is not None:
            self.imu_log.append((m.timestamp, m.accelerometer_m_s2[2]))

    # ---------- publishing ----------
    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def stream(self):
        # Stop streaming once PX4 is asked to Land/Return: our setpoints land on the same uORB
        # trajectory_setpoint topic and would hide the descent from PX4's land detector.
        if not self.streaming:
            return
        m = OffboardControlMode()
        m.timestamp = self.now_us()
        m.position = not self.attitude_mode
        m.attitude = self.attitude_mode
        self.pub_mode.publish(m)
        if self.attitude_mode:
            a = VehicleAttitudeSetpoint()
            a.timestamp = self.now_us()
            a.q_d = [float(v) for v in self.att_q]
            a.thrust_body = [0.0, 0.0, -1.0]
            a.yaw_sp_move_rate = 0.0
            self.pub_att.publish(a)
        else:
            t = TrajectorySetpoint()
            t.timestamp = self.now_us()
            t.position = [float(v) for v in self.sp]
            t.velocity = [NAN, NAN, NAN]
            t.acceleration = [NAN, NAN, NAN]
            t.yaw = float(self.yaw_sp)
            t.yawspeed = NAN
            self.pub_traj.publish(t)

    def command(self, cmd, p1=0.0, p2=0.0):
        c = VehicleCommand()
        c.timestamp = self.now_us()
        c.command = cmd
        c.param1 = float(p1)
        c.param2 = float(p2)
        c.target_system = 1
        c.target_component = 1
        c.source_system = 1
        c.source_component = 1
        c.from_external = True
        self.pub_cmd.publish(c)

    # ---------- helpers ----------
    def spin_for(self, seconds, sample=None):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if sample:
                sample()

    def wait_until(self, cond, timeout, what):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        self.get_logger().error(f'timeout waiting for {what}')
        return False

    def pos_err(self):
        p = self.lpos
        return math.dist((p.x, p.y, p.z), self.sp)

    def log(self, msg):
        print(msg, flush=True)

    # ---------- test sequence ----------
    def arm_and_climb(self, alt):
        self.wait_until(lambda: self.lpos is not None and self.status is not None and self.odom is not None,
                        60, 'PX4 topics')
        self.sp = [self.lpos.x, self.lpos.y, -alt]
        self.yaw_sp = yaw_of(self.odom.q)
        self.spin_for(1.5)
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)   # custom main mode 6 = Offboard
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
        ok = self.wait_until(lambda: self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED and
                             self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD, 20, 'arm + offboard')
        if not ok:
            return False
        self.t_armed_px4 = self.status.timestamp
        self.log(f'armed, climbing to {alt} m')
        return self.wait_until(lambda: self.pos_err() < 0.5, 90, f'reach {alt} m')

    def test_hover(self):
        self.log('[hover] holding 10 m for 20 s')
        rates = []
        self.spin_for(20, lambda: rates.append(self.odom.angular_velocity[0]) if self.odom else None)
        ht = re.search(r'hover_thrust:\s*([-\d.]+)', px4_listener('hover_thrust_estimate'))
        mot = re.search(r'control:\s*\[([^\]]+)\]', px4_listener('actuator_motors'))
        hover_thrust = float(ht.group(1)) if ht else NAN
        motors = [float(v) for v in mot.group(1).split(',')[:4]] if mot else []
        self.results['hover_thrust'] = hover_thrust
        self.results['hover_motor_cmd'] = sum(motors) / len(motors) if motors else NAN
        self.results['hover_rate_rms'] = rms(rates[-200:])
        self.log(f'[hover] hover thrust estimate = {hover_thrust:.3f}, mean motor command = '
                 f'{self.results["hover_motor_cmd"]:.3f}, roll-rate RMS = {self.results["hover_rate_rms"]:.4f} rad/s')

    def test_stability(self):
        self.log('[stability] 20 m sideways step + 90 deg yaw step')
        start = [self.lpos.x, self.lpos.y, self.lpos.z]
        self.sp = [start[0] + 20.0, start[1], start[2]]
        self.yaw_sp = yaw_of(self.odom.q) + math.pi / 2
        tilts, rates, t0 = [], [], time.time()
        settle = None

        def sample():
            nonlocal settle
            if self.odom is None or self.lpos is None:
                return
            tilts.append(tilt_deg(self.odom.q))
            rates.append((time.time(), math.sqrt(sum(w * w for w in self.odom.angular_velocity))))
            if settle is None and self.pos_err() < 0.5:
                settle = time.time() - t0
        self.spin_for(25, sample)
        tail = [r for (t, r) in rates if t > time.time() - 5]
        self.results['peak_tilt_deg'] = max(tilts) if tilts else NAN
        self.results['settle_s'] = settle if settle is not None else NAN
        self.results['residual_rate_rms'] = rms(tail)
        self.results['final_pos_err'] = self.pos_err()
        self.log(f'[stability] peak tilt {self.results["peak_tilt_deg"]:.1f} deg, settled (<0.5 m) after '
                 f'{self.results["settle_s"]:.1f} s, residual body-rate RMS {self.results["residual_rate_rms"]:.4f} rad/s, '
                 f'final error {self.results["final_pos_err"]:.2f} m')

    def test_thrust(self):
        self.log('[thrust] climbing to 20 m, then 1.5 s at full collective thrust')
        self.sp = [self.lpos.x, self.lpos.y, -20.0]
        self.wait_until(lambda: self.pos_err() < 0.5, 60, 'reach 20 m')
        self.spin_for(4)
        yaw = yaw_of(self.odom.q)
        self.att_q = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        # The accelerometer measures specific force = thrust / mass (body z, FRD: negative = up),
        # so at level attitude T/W = -acc_z / g, with no estimator lag. Window timed on PX4's clock.
        self.imu_log = []
        self.attitude_mode = True
        self.spin_for(1.5)
        self.attitude_mode = False
        self.sp = [self.lpos.x, self.lpos.y, self.lpos.z]
        log, self.imu_log = self.imu_log, None
        # PX4 switches to full thrust a little after we ask, so use the plateau: samples above 1.2 g,
        # median to ignore the spin-up edge.
        win = sorted(-az for (t, az) in log if -az > 1.2 * G)
        f = win[len(win) // 2] if win else NAN
        self.results['tw_ratio'] = f / G
        self.log(f'[thrust] specific force {f:.2f} m/s^2 over {len(win)} IMU samples  ->  '
                 f'thrust-to-weight {self.results["tw_ratio"]:.2f} : 1')
        self.spin_for(6)

    def test_flight_time(self):
        self.log('[flight-time] hovering at 10 m until the battery failsafe (this takes ~16 min)')
        last = 0
        while True:
            rclpy.spin_once(self, timeout_sec=0.05)
            s = self.status
            if s.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_RTL or s.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                break
            if time.time() - last > 60 and self.batt is not None:
                last = time.time()
                mins = (s.timestamp - self.t_armed_px4) / 60e6
                self.log(f'  {mins:5.1f} min  battery {self.batt.remaining * 100:5.1f} %')
        mins = (self.status.timestamp - self.t_armed_px4) / 60e6
        self.results['flight_time_min'] = mins
        self.log(f'[flight-time] battery failsafe after {mins:.1f} min (simulated time), '
                 f'battery {self.batt.remaining * 100:.1f} %, PX4 mode {self.status.nav_state}')

    def land(self):
        self.log('[land] descending to 3 m, then Land')
        self.sp = [self.lpos.x, self.lpos.y, -3.0]
        self.wait_until(lambda: self.pos_err() < 0.5, 120, 'descend to 3 m')
        self.streaming = False
        self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        if self.wait_until(lambda: self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED, 90, 'landing + disarm'):
            self.log('[land] landed and disarmed')
        else:
            self.log(f'[land] still armed, PX4 mode {self.status.nav_state}, z {self.lpos.z:.1f} m')

    def report(self):
        r = self.results
        rows = []
        if 'hover_thrust' in r:
            rows.append(('Hover throttle', f'{r["hover_thrust"] * 100:.0f} % (motor cmd {r["hover_motor_cmd"] * 100:.0f} %)',
                         '40-60 %', 0.40 <= r['hover_thrust'] <= 0.60))
        if 'residual_rate_rms' in r:
            rows.append(('Stability', f'tilt {r["peak_tilt_deg"]:.0f} deg, settle {r["settle_s"]:.1f} s, rate RMS {r["residual_rate_rms"]:.3f}',
                         'no oscillation', r['residual_rate_rms'] < 0.05 and r['final_pos_err'] < 0.5))
        if 'tw_ratio' in r:
            rows.append(('Thrust-to-weight', f'{r["tw_ratio"]:.2f} : 1', '~2.9 : 1', 2.6 <= r['tw_ratio'] <= 3.2))
        if 'flight_time_min' in r:
            rows.append(('Flight time', f'{r["flight_time_min"]:.1f} min', '15-18 min', 15 <= r['flight_time_min'] <= 18))
        print('\n==== GARUDA Stage 2 results ====')
        for name, val, target, ok in rows:
            print(f'{"PASS" if ok else "FAIL"}  {name:<17} {val:<48} target {target}')
        return all(ok for *_, ok in rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--flight-time', action='store_true', help='only run the battery flight-time test')
    args = ap.parse_args()
    rclpy.init()
    n = Stage2Test(args.flight_time)
    ok = False
    try:
        if n.arm_and_climb(10.0):
            if args.flight_time:
                n.test_flight_time()
            else:
                n.test_hover()
                n.test_stability()
                n.test_thrust()
                n.land()
            ok = n.report()
    finally:
        n.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
