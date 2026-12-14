"""Self-check for forklift_controller's heights, with a pretend servo: python3 sim/test_forklift_controller.py
(sourced workspace, its own ROS_DOMAIN_ID)."""
import rclpy
from rclpy.parameter import Parameter
from mbot_competition.forklift_controller import ForkliftController


class Servo:
    at = 434

    def set_position(self, p):
        self.at = p

    def get_position(self):
        return self.at

    def disable_torque(self):
        pass


rclpy.init()
node = ForkliftController()
assert not node._move(0.0)[0]                                   # hardware off: never moves
node.servo, node.bottom, node.port, node._close_gpio = Servo(), 434, type('P', (), {'closePort': lambda s: 0})(), lambda: 0
node.set_parameters([Parameter('counts_per_mm', value=48.3), Parameter('travel_mm', value=128.0)])
assert node._move(127.0)[0] and node.servo.at == 434 + 6134     # more than a turn up
assert node._move(0.0)[0] and node.servo.at == 434
assert not node._move(-1.0)[0] and not node._move(129.0)[0] and node.servo.at == 434
node.set_parameters([Parameter('counts_per_mm', value=-48.3)])
assert node._move(10.0)[0] and node.servo.at == 434 - 483       # the other way round
node.destroy_node()
print('forklift_controller self-check OK')
