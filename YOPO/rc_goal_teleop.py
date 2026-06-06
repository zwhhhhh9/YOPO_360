#!/usr/bin/env python3
"""
RC -> goal teleop node (Xbox Wireless Controller, 蓝牙).

读取 Xbox 手柄(Linux joystick API, /dev/input/js0)的【右摇杆】两个轴, 映射成
【世界系下半径 radius 的圆盘内一点】(默认 radius=10m), 即以当前里程计位置为圆心、
沿固定的世界系方向(不随机头 yaw 旋转)偏移, 作为目标点发布到 /move_base_simple/goal
(geometry_msgs/PoseStamped), 供 YOPO planner 使用; 同时发布一个黄色 Marker 到
/rc_goal_marker 供 RViz 可视化。

轴映射 (实测蓝牙 Xbox, js0):
  - 右摇杆左右 = axis 2 (RX, 左=-32767 右=+32767)
  - 右摇杆上下 = axis 3 (RY, 上=-32767 下=+32767)
  归一化: n = clamp(value/32767, -1, 1), 死区后乘 radius。
约定:
  - 左右(axis_x) -> 世界 x; 上下(axis_y) -> 世界 y; 回中 -> 偏移 0 -> 悬停。
  - 方向不对就翻 ~invert_x / ~invert_y (手柄上推 axis_y 为负, 默认 invert_y=True 让"上"=+y)。

参数(ROS private params):
  ~js_device(/dev/input/js0) ~axis_x(2) ~axis_y(3) ~axis_max(32767)
  ~invert_x(False) ~invert_y(True) ~deadzone(0.08)
  ~radius(10.0) ~fixed_height(0.8)
  ~odom_topic(/sim/odom) ~goal_topic(/move_base_simple/goal) ~world_frame(world)
  ~marker_topic(/rc_goal_marker) ~rate(20.0) ~calibrate(False)
"""
import os
import math
import struct
import threading

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker

_JS_EVENT = struct.Struct("IhBB")   # time(u32) value(s16) type(u8) number(u8)
_JS_AXIS = 0x02
_JS_BUTTON = 0x01


class RCGoalTeleop:
    def __init__(self):
        rospy.init_node("rc_goal_teleop")
        g = rospy.get_param
        self.js_device = g("~js_device", "/dev/input/js0")
        self.axis_x = int(g("~axis_x", 2))   # 右摇杆左右 (RX)
        self.axis_y = int(g("~axis_y", 3))   # 右摇杆上下 (RY)
        self.axis_max = float(g("~axis_max", 32767.0))
        self.invert_x = bool(g("~invert_x", True))
        self.invert_y = bool(g("~invert_y", True))   # 手柄"上"= 负, 翻转后"上"= +y
        self.swap_xy = bool(g("~swap_xy", True))     # True: 左右->世界y, 上下->世界x
        self.deadzone = float(g("~deadzone", 0.08))
        self.radius = float(g("~radius", 10.0))
        self.fixed_height = float(g("~fixed_height", 0.8))
        self.odom_topic = g("~odom_topic", "/sim/odom")
        self.goal_topic = g("~goal_topic", "/move_base_simple/goal")
        self.marker_topic = g("~marker_topic", "/rc_goal_marker")
        self.world_frame = g("~world_frame", "world")
        self.rate_hz = float(g("~rate", 20.0))
        self.calibrate = bool(g("~calibrate", False))

        self._lock = threading.Lock()
        self._pos = None
        self._axes = {}   # axis number -> raw value

        try:
            self._fd = os.open(self.js_device, os.O_RDONLY)
        except OSError as e:
            rospy.logfatal("无法打开 %s: %s (手柄是否连上/设备是否映射进容器? 见 --device)",
                           self.js_device, e)
            raise

        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=1, tcp_nodelay=True)
        self._goal_pub = rospy.Publisher(self.goal_topic, PoseStamped, queue_size=1)
        self._marker_pub = rospy.Publisher(self.marker_topic, Marker, queue_size=1)

        threading.Thread(target=self._reader, daemon=True).start()
        rospy.loginfo("rc_goal_teleop(Xbox): %s  axis_x=%d axis_y=%d  invert_x=%s invert_y=%s  "
                      "radius=%.1fm -> %s%s",
                      self.js_device, self.axis_x, self.axis_y, self.invert_x, self.invert_y,
                      self.radius, self.goal_topic, "  [CALIBRATE]" if self.calibrate else "")

    def _odom_cb(self, msg):
        with self._lock:
            self._pos = np.array([msg.pose.pose.position.x,
                                  msg.pose.pose.position.y,
                                  msg.pose.pose.position.z])

    def _reader(self):
        """阻塞读取 js0 的 8 字节事件, 更新各轴当前值。"""
        buf = b""
        while not rospy.is_shutdown():
            try:
                data = os.read(self._fd, 64)
            except OSError as e:
                rospy.logerr_throttle(1.0, "读取 %s 失败: %s", self.js_device, e)
                rospy.sleep(0.2)
                continue
            if not data:
                continue
            buf += data
            while len(buf) >= _JS_EVENT.size:
                _t, val, typ, num = _JS_EVENT.unpack(buf[:_JS_EVENT.size])
                buf = buf[_JS_EVENT.size:]
                if typ & _JS_AXIS:   # 轴事件 (忽略 0x80 init 标志)
                    with self._lock:
                        self._axes[num] = val
            if self.calibrate:
                with self._lock:
                    snap = dict(self._axes)
                rospy.loginfo_throttle(0.15, "axes=%s" %
                                       " ".join("%d:%d" % (k, snap[k]) for k in sorted(snap)))

    def _norm(self, axis, invert):
        """轴原始值 -> [-1,1] (中位0), 带死区与可反向。"""
        with self._lock:
            v = self._axes.get(axis, 0)
        n = max(-1.0, min(1.0, v / self.axis_max))
        if abs(n) < self.deadzone:
            n = 0.0
        return -n if invert else n

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            if not self.calibrate and self._pos is not None:
                nx = self._norm(self.axis_x, self.invert_x)   # 左右摇杆
                ny = self._norm(self.axis_y, self.invert_y)   # 上下摇杆
                if self.swap_xy:
                    bx = ny * self.radius     # 上下 -> 世界 x
                    by = nx * self.radius     # 左右 -> 世界 y
                else:
                    bx = nx * self.radius     # 左右 -> 世界 x
                    by = ny * self.radius     # 上下 -> 世界 y
                m = math.hypot(bx, by)           # 限制在半径 radius 的圆盘内
                if m > self.radius:
                    bx *= self.radius / m
                    by *= self.radius / m
                with self._lock:
                    px, py = self._pos[0], self._pos[1]
                wx = px + bx                     # 世界系方向 (不随机头旋转)
                wy = py + by

                now = rospy.Time.now()
                msg = PoseStamped()
                msg.header.stamp = now
                msg.header.frame_id = self.world_frame
                msg.pose.position.x = wx
                msg.pose.position.y = wy
                msg.pose.position.z = self.fixed_height
                msg.pose.orientation.w = 1.0
                self._goal_pub.publish(msg)
                self._publish_marker(wx, wy, now)
            rate.sleep()

    def _publish_marker(self, wx, wy, stamp):
        """在 RViz 中以彩色小球可视化当前遥控目标点。"""
        mk = Marker()
        mk.header.stamp = stamp
        mk.header.frame_id = self.world_frame
        mk.ns = "rc_goal"
        mk.id = 0
        mk.type = Marker.SPHERE
        mk.action = Marker.ADD
        mk.pose.position.x = wx
        mk.pose.position.y = wy
        mk.pose.position.z = self.fixed_height
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = 1.2   # 直径 1.2m
        mk.color.r = 1.0
        mk.color.g = 1.0
        mk.color.b = 0.0   # 亮黄
        mk.color.a = 1.0
        self._marker_pub.publish(mk)


if __name__ == "__main__":
    try:
        RCGoalTeleop().spin()
    except rospy.ROSInterruptException:
        pass
