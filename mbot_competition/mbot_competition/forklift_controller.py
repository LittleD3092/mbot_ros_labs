#!/usr/bin/env python3
"""Guarded Dynamixel forklift service adapter.

No movement is possible until enable_hardware=true AND the heights are set.
This adapter targets the MBot servo library's X-series wrapper. Verify the servo model,
ID, UART, and safe travel limits on the actual mechanism before enabling it.
"""
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


# Services /forklift/<name>: on the floor, carrying, above a crate to stack on it, set down on a crate
HEIGHTS = ('lower', 'lift', 'raise', 'release')


class ForkliftController(Node):
    def __init__(self):
        super().__init__('mbot_forklift_controller')
        self.declare_parameter('enable_hardware', False)
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('servo_id', 1)
        # Heights are mm above where the fork stood when this node started: all the way DOWN
        self.declare_parameter('counts_per_mm', 0.0)     # negative if the fork goes up with smaller numbers
        self.declare_parameter('travel_mm', 0.0)         # never higher than this
        self.declare_parameter('speed', 120)             # 0.229 rpm each; 0 is full speed
        for name in HEIGHTS:
            self.declare_parameter(f'{name}_mm', -1.0)
        self.bottom = None
        self.declare_parameter('position_tolerance', 25)
        self.declare_parameter('motion_timeout_sec', 8.0)
        self.servo = None
        if self.get_parameter('enable_hardware').value:
            self._initialize_servo()
        else:
            self.get_logger().warn(
                'Forklift hardware disabled. Set enable_hardware=true only after '
                'mechanical calibration and a safe unloaded test.')

        for name in HEIGHTS:
            self.create_service(Trigger, f'/forklift/{name}', lambda _, response, name=name: self.on_call(name, response))

    def _initialize_servo(self):
        if not self.get_parameter('counts_per_mm').value or self.get_parameter('travel_mm').value <= 0:
            raise RuntimeError('Set counts_per_mm and travel_mm (config/forklift.yaml)')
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
            self.bottom = self._find_bottom()
            self.servo.set_pos_ctl_speed(int(self.get_parameter('speed').value))
            self.servo.enable_torque()
            self.get_logger().warn(f'Forklift ready. Its position now ({self.bottom}) is taken as the BOTTOM: '
                                   'if the fork is not all the way down, stop and lower it first')
        except Exception as e:
            self.get_logger().error(f'Forklift initialization failed: {e}')
            raise

    def _find_bottom(self, patience=30.0):
        """The servo's position now. While a whole launch file starts, answers get lost: keep asking."""
        deadline = time.monotonic() + patience
        while True:
            self.servo.disable_torque()
            self.servo.set_control_mode('extended_position')     # the full lift is more than a turn
            # Without an answer, get_position returns 0: never take that for the bottom
            reads = [self.servo.get_position() for _ in range(3)]
            if 0 not in reads and max(reads) - min(reads) <= 10:
                return reads[-1]
            if time.monotonic() > deadline:
                raise RuntimeError(f'No steady position from the forklift servo: {reads}. Check its power, wires and ID')
            self.get_logger().warn(f'No steady position from the forklift servo yet: {reads}. Asking again')
            time.sleep(1.0)

    def _move(self, height):
        if self.servo is None:
            return False, 'Forklift hardware is disabled or not initialized'
        if not 0 <= height <= self.get_parameter('travel_mm').value:
            return False, f'{height} mm is not set or out of reach (config/forklift.yaml)'
        target = self.bottom + round(height * self.get_parameter('counts_per_mm').value)
        tolerance = int(self.get_parameter('position_tolerance').value)
        timeout = float(self.get_parameter('motion_timeout_sec').value)
        self.servo.set_position(int(target))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            current = self.servo.get_position()
            if current is not None and abs(int(target) - int(current)) <= tolerance:
                return True, f'Fork at {height:.0f} mm'
            time.sleep(0.1)
        return False, f'Timeout moving to {height:.0f} mm; inspect mechanism'

    def on_call(self, name, response):
        response.success, response.message = self._move(self.get_parameter(f'{name}_mm').value)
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
