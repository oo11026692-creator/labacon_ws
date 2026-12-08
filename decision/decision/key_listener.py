#!/usr/bin/env python3
"""O 키: 자율주행 시작/정지 토글, 스페이스: 즉시 정지.

X11 의 키 상태를 직접 읽으므로 MORAI 창에 포커스가 있어도 동작한다.
(다른 창에서 친 o / 스페이스에도 반응하니 주의.)
출력 /decision/enable (Bool, 10Hz)
"""
import ctypes
import ctypes.util

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class XKeys:
    def __init__(self):
        self.x = ctypes.CDLL(ctypes.util.find_library('X11') or 'libX11.so.6')
        self.x.XOpenDisplay.restype = ctypes.c_void_p
        self.x.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self.x.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.x.XKeysymToKeycode.restype = ctypes.c_ubyte
        self.x.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.c_char * 32]
        self.display = self.x.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError('X11 디스플레이를 열 수 없습니다 (DISPLAY 확인)')

    def code(self, keysym):
        return self.x.XKeysymToKeycode(self.display, keysym)

    def pressed(self, code):
        keys = (ctypes.c_char * 32)()
        self.x.XQueryKeymap(self.display, keys)
        return bool(keys.raw[code // 8] & (1 << (code % 8)))


class KeyListener(Node):
    def __init__(self):
        super().__init__('key_listener')
        self.keys = XKeys()
        self.o = self.keys.code(0x006F)      # 'o'
        self.space = self.keys.code(0x0020)
        # 갈림길 방향: a 왼쪽, w 직진, d 오른쪽
        self.choices = {self.keys.code(0x0061): 'LEFT', self.keys.code(0x0077): 'STRAIGHT',
                        self.keys.code(0x0064): 'RIGHT'}
        self.down = set()
        self.choice_pub = self.create_publisher(String, '/decision/choice', 5)
        self.enabled = False
        self.o_was = False
        self.pub = self.create_publisher(Bool, '/decision/enable', 10)
        self.create_timer(0.02, self.poll)
        self.create_timer(0.1, lambda: self.pub.publish(Bool(data=self.enabled)))
        self.get_logger().info('O: 자율주행 시작/정지, Space: 정지, 갈림길에서 A/W/D: 왼쪽/직진/오른쪽')

    def poll(self):
        o_now = self.keys.pressed(self.o)
        before = self.enabled
        if o_now and not self.o_was:
            self.enabled = not self.enabled
        if self.keys.pressed(self.space):
            self.enabled = False
        self.o_was = o_now
        for code, name in self.choices.items():
            if self.keys.pressed(code):
                if code not in self.down and self.enabled:
                    self.choice_pub.publish(String(data=name))
                    self.get_logger().info(f'방향 선택: {name}')
                self.down.add(code)
            else:
                self.down.discard(code)
        if before != self.enabled:
            self.get_logger().info('자율주행 ' + ('시작' if self.enabled else '정지'))


def main():
    rclpy.init()
    try:
        rclpy.spin(KeyListener())
    except KeyboardInterrupt:
        pass
