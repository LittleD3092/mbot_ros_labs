#!/usr/bin/env python3
"""Guarded Dynamixel forklift service adapter.

No movement is possible until enable_hardware=true AND calibrated positions are set.
This adapter targets the MBot servo library's X-series wrapper. Verify the servo model,
ID, UART, and safe travel limits on the actual mechanism before enabling it.
"""
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class ForkliftController(Node):
    def __init__(self):
        super().__init__('mbot_forklift_controller')
        self.declare_parameter('enable_hardware', False)
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('servo_id', 1)
        self.declare_parameter('lower_position', -1)
        self.declare_parameter('lift_position', -1)
        self.declare_parameter('position_tolerance', 25)
        self.declare_parameter('motion_timeout_sec', 8.0)
        self.servo = None
        if self.get_parameter('enable_hardware').value:
            self._initialize_servo()
        else:
            self.get_logger().warn(
                'Forklift hardware disabled. Set enable_hardware=true only after '
                'mechanical calibration and a safe unloaded test.')

        self.create_service(Trigger, '/forklift/lift', self.lift_cb)
        self.create_service(Trigger, '/forklift/lower', self.lower_cb)

    def _initialize_servo(self):
        lower = int(self.get_parameter('lower_position').value)
        lift = int(self.get_parameter('lift_position').value)
        if lower < 0 or lift < 0 or lower > 4095 or lift > 4095:
            raise RuntimeError('Set calibrated lower_position and lift_position in [0,4095]')
        try:
            from dynamixel_sdk import PortHandler
            from mbot_servo_library import initialize_GPIO, close_GPIO, GPIOPacketHandler
            from mbot_servo_library.xseries_wrapper import BAUDRATE, Servo
            initialize_GPIO()
            self._close_gpio = close_GPIO
            port = PortHandler(self.get_parameter('port').value)
            if not port.openPort():
                raise RuntimeError('Could not open Dynamixel UART port')
            if not port.setBaudRate(BAUDRATE):
                port.closePort()
                raise RuntimeError('Could not set Dynamixel baud rate')
            self.port = port
            self.servo = Servo(int(self.get_parameter('servo_id').value),
                               port, GPIOPacketHandler())
            self.servo.disable_torque()
            self.servo.set_control_mode('position')
            self.servo.enable_torque()
            self.get_logger().info('Forklift servo initialized')
        except Exception:
            self.get_logger().exception('Forklift initialization failed')
            raise

    def _move(self, target):
        if self.servo is None:
            return False, 'Forklift hardware is disabled or not initialized'
        tolerance = int(self.get_parameter('position_tolerance').value)
        timeout = float(self.get_parameter('motion_timeout_sec').value)
        self.servo.set_position(int(target))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            current = self.servo.get_position()
            if current is not None and abs(int(target) - int(current)) <= tolerance:
                return True, f'Reached calibrated position {target}'
            time.sleep(0.1)
        return False, f'Timeout moving to position {target}; inspect mechanism'

    def lift_cb(self, request, response):
        ok, msg = self._move(self.get_parameter('lift_position').value)
        response.success, response.message = ok, msg
        return response

    def lower_cb(self, request, response):
        ok, msg = self._move(self.get_parameter('lower_position').value)
        response.success, response.message = ok, msg
        return response

    def destroy_node(self):
        try:
            if self.servo is not None:
                self.servo.disable_torque()
                self.port.closePort()
                self._close_gpio()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ForkliftController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
