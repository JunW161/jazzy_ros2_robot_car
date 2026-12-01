#!/usr/bin/env python3
"""Request a verified STOP from the *sole* /cmd_vel publisher (Command Mux).

Do not create a second /cmd_vel publisher: that would invalidate ownership.
If the service or acknowledgement is missing, report UNKNOWN, not STOPPED.
"""
import sys
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    node = Node('delivery_robot_stop_robot')
    ok = False
    try:
        client = node.create_client(Trigger, '/delivery_robot/cmd_mux/stop')
        if not client.wait_for_service(timeout_sec=2.0):
            print('UNCONFIRMED: cmd mux STOP service unavailable', file=sys.stderr)
            return 2
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        ok = bool(future.done() and future.result() is not None and future.result().success)
        print('STOP ACKNOWLEDGED BY MUX' if ok else
              'UNCONFIRMED: STOP not acknowledged; isolate motor power if unsafe',
              file=sys.stdout if ok else sys.stderr)
        return 0 if ok else 2
    except Exception as exc:
        print(f'UNCONFIRMED: STOP request failed: {exc}', file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
