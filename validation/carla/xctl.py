"""Tiny X11 helper for present.sh: list, place and click windows on the recording display.

The recording display (Xephyr) has no window manager, so windows are placed directly and
Groot2 is driven with XTEST clicks.

  xctl.py list
  xctl.py place <name-substring> X Y W H
  xctl.py raise <name-substring>
  xctl.py click X Y
  xctl.py dclick X Y
  xctl.py select X Y    (triple click, selects a text field)
  xctl.py type TEXT
"""
import sys
import time

from Xlib import X, XK, display
from Xlib.ext import xtest

d = display.Display()
root = d.screen().root


def windows():
    out = []
    for w in root.query_tree().children:
        try:
            name = w.get_wm_name() or ""
            attrs = w.get_attributes()
            if attrs.map_state != X.IsViewable:
                continue
            g = w.get_geometry()
            out.append((w, name, g))
        except Exception:
            pass
    return out


def click(x, y):
    xtest.fake_input(d, X.MotionNotify, x=x, y=y)
    d.sync()
    time.sleep(0.15)
    xtest.fake_input(d, X.ButtonPress, 1)
    d.sync()
    time.sleep(0.05)
    xtest.fake_input(d, X.ButtonRelease, 1)
    d.sync()


def type_text(text):
    for ch in text:
        keysym = XK.string_to_keysym(ch) if ch.isalnum() else XK.string_to_keysym(
            {".": "period", ":": "colon", " ": "space", "/": "slash", "_": "underscore"}.get(ch, ch))
        code = d.keysym_to_keycode(keysym)
        shift = ch.isupper() or ch in ":_"
        if shift:
            xtest.fake_input(d, X.KeyPress, d.keysym_to_keycode(XK.XK_Shift_L))
        xtest.fake_input(d, X.KeyPress, code)
        xtest.fake_input(d, X.KeyRelease, code)
        if shift:
            xtest.fake_input(d, X.KeyRelease, d.keysym_to_keycode(XK.XK_Shift_L))
        d.sync()
        time.sleep(0.02)


cmd = sys.argv[1]
if cmd == "list":
    for w, name, g in windows():
        print(f"{w.id:#x} {g.x},{g.y} {g.width}x{g.height} {name!r}")
elif cmd == "place":
    sub, x, y, w_, h = sys.argv[2], *map(int, sys.argv[3:7])
    for w, name, g in windows():
        if sub.lower() in str(name).lower():
            w.configure(x=x, y=y, width=w_, height=h)
            d.sync()
            print("placed", name)
            break
    else:
        print("no window matching", sub)
elif cmd == "raise":
    for w, name, g in windows():
        if sys.argv[2].lower() in str(name).lower():
            w.configure(stack_mode=X.Above)
            d.sync()
            break
elif cmd == "click":
    click(int(sys.argv[2]), int(sys.argv[3]))
elif cmd == "dclick":
    click(int(sys.argv[2]), int(sys.argv[3]))
    time.sleep(0.08)
    click(int(sys.argv[2]), int(sys.argv[3]))
elif cmd == "select":
    for _ in range(3):
        click(int(sys.argv[2]), int(sys.argv[3]))
        time.sleep(0.06)
elif cmd == "type":
    type_text(sys.argv[2])
