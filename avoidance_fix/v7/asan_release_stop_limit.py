#!/usr/bin/env python3
"""Release the speed limit 0 that a cancelled comfortable stop leaves behind.

Autoware's mrm_handler calls COMFORTABLE_STOP with a 10 ms timeout. Under load the call
times out although the operator did set "max speed 0"; the handler goes on to EMERGENCY_STOP
and later cancels only that one. The truck then stays at speed 0 for ever although everything is
NORMAL again. The limit is cleared only when the handler itself has reported NORMAL for 1 s,
and only the one set by that operator.
"""
import os
import time
import rclpy
from autoware_adapi_v1_msgs.msg import MrmState
from autoware_internal_planning_msgs.msg import VelocityLimit, VelocityLimitClearCommand
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile

SENDER = 'mrm_comfortable_stop_operator'
LIMIT = '/planning/scenario_planning/max_velocity_candidates'
CLEAR = '/planning/scenario_planning/clear_velocity_limit'
HOLD_S = 1.0


def main():
    rclpy.init(args=[])
    node = rclpy.create_node('asan_release_stop_limit')
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state = {'limited': False, 'normal_since': None}
    publisher = node.create_publisher(VelocityLimitClearCommand, CLEAR, latched)

    def on_limit(message):
        if message.sender == SENDER:
            state['limited'] = True
            node.get_logger().warning(f'comfortable stop set max speed {message.max_velocity:.1f} m/s')

    def on_clear(message):
        if message.sender == SENDER and message.command:
            state['limited'] = False

    def on_mrm(message):
        normal = message.state == MrmState.NORMAL and message.behavior == MrmState.NONE
        if not normal:
            state['normal_since'] = None
        elif state['normal_since'] is None:
            state['normal_since'] = time.monotonic()

    parent = os.getppid()

    def check():
        if os.getppid() != parent:   # Autoware was closed: a leftover copy would block the next start
            raise KeyboardInterrupt
        since = state['normal_since']
        if state['limited'] and since is not None and time.monotonic() - since >= HOLD_S:
            publisher.publish(VelocityLimitClearCommand(stamp=node.get_clock().now().to_msg(), command=True, sender=SENDER))
            state['limited'] = False
            node.get_logger().warning('system NORMAL again: released the leftover speed limit of the comfortable stop')

    node.create_subscription(VelocityLimit, LIMIT, on_limit, latched)
    node.create_subscription(VelocityLimitClearCommand, CLEAR, on_clear, latched)
    node.create_subscription(MrmState, '/api/fail_safe/mrm_state', on_mrm, latched)
    node.create_timer(0.2, check)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
