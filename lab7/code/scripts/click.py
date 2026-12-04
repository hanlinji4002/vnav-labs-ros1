#!/usr/bin/env python3
"""Click at screen position (x, y) on DISPLAY :0 through the XTest extension. Usage: click.py x y"""
import ctypes, sys, time
x11 = ctypes.CDLL("libX11.so.6"); xtst = ctypes.CDLL("libXtst.so.6")
x11.XOpenDisplay.restype = ctypes.c_void_p
d = ctypes.c_void_p(x11.XOpenDisplay(b":0"))
x, y = int(sys.argv[1]), int(sys.argv[2])
xtst.XTestFakeMotionEvent(d, -1, x, y, 0); x11.XFlush(d); time.sleep(0.15)
xtst.XTestFakeButtonEvent(d, 1, 1, 0); x11.XFlush(d); time.sleep(0.08)
xtst.XTestFakeButtonEvent(d, 1, 0, 0); x11.XFlush(d); time.sleep(0.1)
x11.XCloseDisplay(d)
