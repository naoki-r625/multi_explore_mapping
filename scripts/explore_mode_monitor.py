#!/usr/bin/env python3
"""
Explore Mode Monitor
====================
ロボットごとに /<robot>/map の既知セル数(-1以外)の増加量(または既知面積の
増加速度)を監視し、window_sec あたりの増加が閾値を sustained_checks 回
連続で下回ったら、そのロボット名を含むマーカー行を stdout に出力する。

判定ロジック本体は multi_explore_mapping.switch_logic.SwitchMonitor(ROS非依存)に
切り出してある。オフライン解析ツールも同じモジュールを使うことで、同じ判定を再現する。

adaptive_explore.launch.py 側がこの stdout を監視し、対象ロボットの
sensor_explore_node を停止して Nav2 + frontier_explore_node を起動する
(センサー→フロンティアの片方向切り替え、ロボットごとに一度きり)。
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

from multi_explore_mapping.switch_logic import MonitorParams, SwitchMonitor, count_known, known_area

# Latched QoS: late subscribers (e.g. rosbag recording started mid-run) still
# receive the last published value immediately.
_LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

SWITCH_MARKER = 'EXPLORE_MODE_SWITCH robot={}'


class ExploreModeMonitor(Node):
    def __init__(self):
        super().__init__('explore_mode_monitor')

        self.declare_parameter('robot_names', ['robot_1', 'robot_2'])
        self.declare_parameter('window_sec', 60.0)
        self.declare_parameter('check_period_sec', 5.0)
        self.declare_parameter('min_increase_cells', 300.0)
        # > 0 なら既知面積の増加速度 [m^2/s] で判定する(min_increase_cells は無視)。
        # <= 0 (既定) なら従来どおり min_increase_cells(窓あたりの既知セル増加数)で判定する。
        self.declare_parameter('min_increase_rate', 0.0)
        self.declare_parameter('warmup_sec', 30.0)
        self.declare_parameter('sustained_checks', 3)
        # > 0: warmup を「既知面積が最初の値からこの面積[m^2]以上増えた時刻」から数える
        self.declare_parameter('rise_area_m2', 0.0)
        # > 0: 既知面積が最初の値からこの面積[m^2]以上増えるまで切り替えない
        self.declare_parameter('min_gain_area_m2', 0.0)

        self.robots = list(self.get_parameter('robot_names').value)
        window_sec = self.get_parameter('window_sec').value
        check_period = self.get_parameter('check_period_sec').value
        warmup_sec = self.get_parameter('warmup_sec').value
        sustained_checks = self.get_parameter('sustained_checks').value
        min_increase_cells = self.get_parameter('min_increase_cells').value
        min_increase_rate = self.get_parameter('min_increase_rate').value
        rise_area_m2 = float(self.get_parameter('rise_area_m2').value)
        min_gain_area_m2 = float(self.get_parameter('min_gain_area_m2').value)

        if min_increase_rate > 0.0:
            mode, threshold, unit = 'rate', min_increase_rate, 'm^2/s'
        else:
            mode, threshold, unit = 'cells', min_increase_cells, f'cells/{window_sec:.0f}s'

        self._params = MonitorParams(
            window_sec=window_sec, check_period_sec=check_period, warmup_sec=warmup_sec,
            sustained_checks=sustained_checks, mode=mode, threshold=threshold,
            rise_area_m2=rise_area_m2, min_gain_area_m2=min_gain_area_m2,
        )
        self._window_sec = window_sec
        self._sustained_checks = sustained_checks

        start_time = self._now()
        self._monitors = {r: SwitchMonitor(self._params, start_time) for r in self.robots}
        self._latest_map = {r: None for r in self.robots}

        # /{robot}/explore_mode: "sensor" → "frontier" (latched, rosbag-recordable)
        self._mode_pubs = {}
        for r in self.robots:
            pub = self.create_publisher(String, f'/{r}/explore_mode', _LATCHED_QOS)
            self._mode_pubs[r] = pub
            msg = String(); msg.data = 'sensor'
            pub.publish(msg)

        for r in self.robots:
            self.create_subscription(
                OccupancyGrid, f'/{r}/map',
                lambda msg, r=r: self._on_map(r, msg),
                qos_profile_sensor_data,
            )

        self.create_timer(check_period, self._check)
        self.get_logger().info(
            f'explore_mode_monitor: watching {self.robots}, mode={mode} '
            f'window={window_sec}s threshold={threshold}{unit} '
            f'warmup={warmup_sec}s sustained={sustained_checks} '
            f'rise={rise_area_m2}m^2 min_gain={min_gain_area_m2}m^2'
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_map(self, robot: str, msg: OccupancyGrid):
        self._latest_map[robot] = msg

    def _check(self):
        now = self._now()

        for r in self.robots:
            monitor = self._monitors[r]
            if monitor.has_switched:
                continue
            msg = self._latest_map[r]

            known = None
            area = None
            if msg is not None:
                known = count_known(msg.data)
                area = known_area(known, msg.info.resolution)

            started_before = monitor.explore_start_time is not None
            result = monitor.step(now, known_cells=known, known_area_m2=area)
            if not started_before and monitor.explore_start_time is not None:
                self.get_logger().info(
                    f'{r}: exploration started (map growing), warmup begins now')

            if result.value is not None:
                self.get_logger().debug(
                    f'{r}: known={known} area={area} value={result.value:.3f} '
                    f'streak={result.streak}/{self._sustained_checks}'
                )

            if result.switched:
                self.get_logger().warn(
                    f'{r}: area growth below threshold -> switching to frontier mode'
                )
                mode_msg = String(); mode_msg.data = 'frontier'
                self._mode_pubs[r].publish(mode_msg)
                print(SWITCH_MARKER.format(r), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = ExploreModeMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
