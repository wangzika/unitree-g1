#!/usr/bin/env python3
"""Explicitly started adapter; only accepts the web gateway's dedicated channel."""
import json
import math
import sys
import threading
import time
from staged_navigation import MAX_FORWARD, MAX_TURN


class MotionGate:
    def __init__(self, now=time.monotonic):
        self.now = now
        self.enabled = False
        self.beat_at = self.cmd_at = -100
        self.cmd = (0., 0., 0.)

    def enable(self, value):
        self.enabled = bool(value)
        self.beat_at = self.now()
        self.cmd_at = -100

    def command(self, values):
        if not all(math.isfinite(x) for x in values):
            self.enabled = False
            return
        self.cmd = (max(0.,min(MAX_FORWARD,values[0])),0.,max(-MAX_TURN,min(MAX_TURN,values[2])))
        self.cmd_at = self.now()

    def output(self):
        now = self.now()
        if not self.enabled:
            return (0., 0., 0.)
        if now - self.beat_at > 1.5:
            self.enabled = False
            return (0., 0., 0.)
        if now - self.cmd_at > .4:
            return (0., 0., 0.)
        return self.cmd


def send_velocity(client, values):
    # Move()/StopMove() in this installed SDK discard the return code.
    # Use their underlying public method so failures close the motion gate.
    code = client.SetVelocity(*values, duration=.25)
    if code != 0:
        raise RuntimeError('Unitree SetVelocity returned %s' % code)


def main():
    import rospy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, String
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    if len(sys.argv) < 2:
        raise SystemExit('Usage: safe_controller.py eth0')
    rospy.init_node('hongtu_web_motion_adapter', disable_signals=False)
    ChannelFactoryInitialize(0, sys.argv[1])
    client = LocoClient()
    client.SetTimeout(.3)
    client.Init()
    gate, lock = MotionGate(), threading.RLock()
    def enable(msg):
        with lock:
            gate.enable(msg.data)
    def heartbeat(msg):
        if msg.data:
            with lock:
                gate.beat_at = gate.now()
    def command(msg):
        with lock:
            gate.command((msg.linear.x, msg.linear.y, msg.angular.z))
    rospy.Subscriber('/hongtu_web/enable', Bool, enable, queue_size=1)
    rospy.Subscriber('/hongtu_web/heartbeat', Bool, heartbeat, queue_size=1)
    rospy.Subscriber('/hongtu_web/cmd_vel', Twist, command, queue_size=1)
    pub = rospy.Publisher('/hongtu_web/adapter_status', String, queue_size=1, latch=True)
    error, last_status, last_stop, moving = None, 0, 0, False
    try:
        while not rospy.is_shutdown():
            with lock:
                output = gate.output()
                try:
                    if any(abs(x) > .0001 for x in output):
                        send_velocity(client, output)
                        moving = True
                        error = None
                    elif moving or time.monotonic() - last_stop > .5:
                        send_velocity(client, (0., 0., 0.))
                        moving, last_stop = False, time.monotonic()
                        error = None
                except Exception as e:
                    error, gate.enabled = str(e), False
                    rospy.logerr_throttle(2, 'Motion SDK error: %s', error)
                if time.monotonic() - last_status > .5:
                    pub.publish(json.dumps(dict(enabled=gate.enabled, error=error, speed_limits=[MAX_FORWARD, 0., MAX_TURN],navigation_mode='staged_forward')))
                    last_status = time.monotonic()
            time.sleep(.05)
    finally:
        try:
            send_velocity(client, (0., 0., 0.))
        except Exception as e:
            rospy.logerr('Final stop request failed: %s', e)


if __name__ == '__main__':
    main()
