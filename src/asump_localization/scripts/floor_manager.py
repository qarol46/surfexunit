#!/usr/bin/env python3
"""Менеджер этажей: сервис смены этажа + перезапуск локализации.

Хостит сервис /floor_manager/set_floor (asump_localization/srv/SetFloor).
При смене этажа:
  1. переключает zones_publisher на координаты нового этажа
     (сервис /zones/set_floor) — ДО перезапуска локализации, т.к.
     pose_initializer нового этажа использует /zones/stairs_pose как seed;
  2. убивает subprocess с rtabmap_localization_floor.launch.py текущего
     этажа и стартует его заново с новым floor:=.

О миссиях нода не знает: оркестрация (доехать до лестницы, подняться,
вызвать set_floor, перезапустить уборку) — в mission_executor.
"""

import os
import signal
import subprocess
import time

from asump_localization.srv import SetFloor
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String


class FloorManager(Node):
    def __init__(self):
        super().__init__('floor_manager')

        self.declare_parameter('floors', ['floor_1'])
        self.declare_parameter('initial_floor', 'floor_1')
        # use_sim_time rclpy объявляет автоматически — только читаем
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('use_rear_camera', True)
        self.declare_parameter('auto_area', 'stairs')
        self.declare_parameter('launch_package', 'asump_localization')
        self.declare_parameter(
            'launch_file', 'rtabmap_localization_floor.launch.py')
        self.declare_parameter(
            'set_floor_service', '/floor_manager/set_floor')
        self.declare_parameter(
            'zones_set_floor_service', '/zones/set_floor')
        self.declare_parameter(
            'current_floor_topic', '/floor_manager/current_floor')
        self.declare_parameter('zones_call_timeout_sec', 10.0)
        self.declare_parameter('launch_stop_timeout_sec', 15.0)
        # Запускать ли лаунч локализации при старте ноды
        # (false — локализацию стартует кто-то другой, нода только
        # переключает зоны и помнит текущий этаж)
        self.declare_parameter('manage_launch', True)

        self.floors = [f for f in self.get_parameter('floors').value if f]
        if not self.floors:
            raise RuntimeError('floor_manager: параметр floors пуст')
        self.current_floor = self.get_parameter('initial_floor').value
        if self.current_floor not in self.floors:
            raise RuntimeError(
                f'floor_manager: initial_floor "{self.current_floor}" '
                f'не входит в floors {self.floors}')

        self.manage_launch = self.get_parameter('manage_launch').value
        self.zones_timeout = self.get_parameter('zones_call_timeout_sec').value
        self.stop_timeout = self.get_parameter('launch_stop_timeout_sec').value

        self.launch_proc = None

        qos_latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.current_floor_pub = self.create_publisher(
            String,
            self.get_parameter('current_floor_topic').value,
            qos_latched,
        )

        self.zones_client = self.create_client(
            SetFloor,
            self.get_parameter('zones_set_floor_service').value)

        # Reentrant, т.к. из callback'а сервиса мы синхронно ждём ответ
        # клиента zones set_floor (крутится MultiThreadedExecutor)
        self.set_floor_srv = self.create_service(
            SetFloor,
            self.get_parameter('set_floor_service').value,
            self.set_floor_callback,
            callback_group=ReentrantCallbackGroup(),
        )

        if self.manage_launch:
            self.start_launch(self.current_floor)

        self.publish_current_floor()
        self.get_logger().info(
            f'Floor manager started, active floor: {self.current_floor}, '
            f'floors: {self.floors}, manage_launch={self.manage_launch}')

    # ----------------------- subprocess локализации -----------------------

    def launch_cmd(self, floor_id):
        use_sim = 'true' if self.get_parameter('use_sim_time').value \
            else 'false'
        use_rear = 'true' if self.get_parameter('use_rear_camera').value \
            else 'false'
        auto_area = self.get_parameter('auto_area').value
        return [
            'ros2', 'launch',
            self.get_parameter('launch_package').value,
            self.get_parameter('launch_file').value,
            f'floor:={floor_id}',
            f'use_sim_time:={use_sim}',
            f'use_rear_camera:={use_rear}',
            f'auto_area:={auto_area}',
        ]

    def start_launch(self, floor_id):
        cmd = self.launch_cmd(floor_id)
        self.get_logger().info(f'Starting floor localization: {cmd}')
        # setsid: убиваем всю группу процессов (ros2 launch -> ноды)
        self.launch_proc = subprocess.Popen(cmd, preexec_fn=os.setsid)

    def stop_launch(self):
        proc = self.launch_proc
        self.launch_proc = None
        if proc is None or proc.poll() is not None:
            return
        self.get_logger().info('Stopping floor localization...')
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=self.stop_timeout)
        except subprocess.TimeoutExpired:
            self.get_logger().warn(
                'Launch did not exit on SIGINT, sending SIGKILL')
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=5.0)
        except ProcessLookupError:
            pass

    # ----------------------------- сервис --------------------------------

    def publish_current_floor(self):
        msg = String()
        msg.data = self.current_floor
        self.current_floor_pub.publish(msg)

    def switch_zones(self, floor_id):
        """Переключает zones_publisher на новый этаж (синхронно)."""
        if not self.zones_client.wait_for_service(
                timeout_sec=self.zones_timeout):
            self.get_logger().error('Zones set_floor service not available')
            return False

        request = SetFloor.Request()
        request.floor_id = floor_id
        future = self.zones_client.call_async(request)

        deadline = time.monotonic() + self.zones_timeout
        while not future.done():
            if time.monotonic() > deadline:
                self.get_logger().error('Zones set_floor call timed out')
                return False
            time.sleep(0.05)

        response = future.result()
        if response is None or not response.success:
            self.get_logger().error(
                'Zones set_floor failed: '
                f'{response.message if response else "no response"}')
            return False
        return True

    def set_floor_callback(self, request, response):
        floor_id = request.floor_id.strip()

        if not floor_id:
            response.success = False
            response.message = 'Empty floor_id'
            return response

        if floor_id not in self.floors:
            response.success = False
            response.message = (
                f'Unknown floor "{floor_id}", known floors: {self.floors}')
            return response

        if floor_id == self.current_floor:
            response.success = True
            response.message = f'Already on floor {floor_id}'
            response.active_floor = self.current_floor
            return response

        self.get_logger().info(
            f'Floor switch requested: {self.current_floor} -> {floor_id}')

        # 1. Сначала зоны: pose_initializer нового этажа стартует сразу
        # и использует /zones/stairs_pose как seed для auto_area=stairs.
        if not self.switch_zones(floor_id):
            response.success = False
            response.message = (
                'Zones switch failed, localization left untouched '
                f'(still on {self.current_floor})')
            return response

        # 2. Перезапуск локализации с картой нового этажа
        if self.manage_launch:
            self.stop_launch()
            self.start_launch(floor_id)

        self.current_floor = floor_id
        self.publish_current_floor()

        response.success = True
        response.message = (
            f'Switched to floor {floor_id}, localization restarting')
        response.active_floor = floor_id
        self.get_logger().info(response.message)
        return response

    def destroy_node(self):
        self.stop_launch()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FloorManager()
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
