"""Move an X window to X, Y on the screen and raise it: `python3 recording/xmove.py WINDOW_ID X Y`.

record.sh --mapping moves the RViz windows with it onto the monitor without the UI: GNOME
opens new windows on the monitor with the mouse pointer and ignores Qt's -geometry, and the
host has no wmctrl or xdotool. Uses only libX11 (on every desktop), through ctypes.
"""
import ctypes, sys
x11 = ctypes.cdll.LoadLibrary('libX11.so.6')
x11.XOpenDisplay.restype = ctypes.c_void_p
d = x11.XOpenDisplay(None)
if not d:
    sys.exit('cannot open display')
win, x, y = int(sys.argv[1], 16), int(sys.argv[2]), int(sys.argv[3])
x11.XMoveWindow(ctypes.c_void_p(d), ctypes.c_ulong(win), x, y)
x11.XRaiseWindow(ctypes.c_void_p(d), ctypes.c_ulong(win))
x11.XFlush(ctypes.c_void_p(d)); x11.XCloseDisplay(ctypes.c_void_p(d))
