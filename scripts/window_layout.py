"""Place the PyBullet window and the hand-camera window so that together they fill the screen (user's request,
2026-12-06): the 3D view on the left, the two hand cameras stacked in a column on the right, both at full height.
Without the camera window the 3D view fills the screen.

Windows only (Win32 calls through ctypes, nothing to install); on other systems it does nothing and the windows
open where the system puts them. Sizes are for the visible frames: Windows 10 adds an invisible resize border of
about 7 px at the left, right and bottom of each window, read here from DWM so the windows meet without gaps. The
process is not DPI aware, so all sizes are in Windows' scaled pixels (1536 x 864 on a 1920 x 1080 screen at 125 %).
"""
import ctypes
import os
import sys

SPI_GETWORKAREA = 0x0030
DWMWA_EXTENDED_FRAME_BOUNDS = 9
SWP_NOZORDER, SWP_NOACTIVATE = 0x0004, 0x0010
HORZRES, DESKTOPHORZRES = 8, 118


def tile(camera_window=None, camera_aspect=None):
    """camera_window: title of the camera window (None: no camera window); camera_aspect: width / height of its
    image. Returns {name: (x, y, w, h)} of the frames placed, {} if nothing was placed."""
    if sys.platform != "win32":
        return {}
    try:
        return _tile(camera_window, camera_aspect)
    except (OSError, AttributeError, ValueError) as e:      # never stop a trial over window placement
        print(f"window layout skipped: {e}")
        return {}


def _tile(camera_window, camera_aspect):
    import ctypes.wintypes as wt
    user32, dwmapi, gdi32 = ctypes.windll.user32, ctypes.windll.dwmapi, ctypes.windll.gdi32
    user32.SetWindowPos.argtypes = [wt.HWND, wt.HWND, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, wt.UINT]
    user32.GetWindowRect.argtypes = user32.GetClientRect.argtypes = [wt.HWND, ctypes.POINTER(wt.RECT)]
    dwmapi.DwmGetWindowAttribute.argtypes = [wt.HWND, wt.DWORD, ctypes.c_void_p, wt.DWORD]

    windows = _own_windows(user32, wt)
    bullet = next((h for title, h in windows.items() if "Bullet" in title), None)
    camera = windows.get(camera_window) if camera_window else None
    if bullet is None:
        raise ValueError("PyBullet window not found")

    area = wt.RECT()
    user32.SystemParametersInfoW(SPI_GETWORKAREA, 0, ctypes.byref(area), 0)
    x0, y0, W, H = area.left, area.top, area.right - area.left, area.bottom - area.top
    hdc = user32.GetDC(None)
    scale = gdi32.GetDeviceCaps(hdc, DESKTOPHORZRES) / max(1, gdi32.GetDeviceCaps(hdc, HORZRES))   # DWM: real px
    user32.ReleaseDC(None, hdc)

    def borders(hwnd):
        """Invisible border (left, top, right, bottom) and the whole frame (width, height) around the client area."""
        wr, cr, vis = wt.RECT(), wt.RECT(), wt.RECT()
        user32.GetWindowRect(hwnd, ctypes.byref(wr))
        user32.GetClientRect(hwnd, ctypes.byref(cr))
        if dwmapi.DwmGetWindowAttribute(hwnd, DWMWA_EXTENDED_FRAME_BOUNDS, ctypes.byref(vis), ctypes.sizeof(vis)) == 0:
            inv = [round(vis.left / scale) - wr.left, round(vis.top / scale) - wr.top,
                   wr.right - round(vis.right / scale), wr.bottom - round(vis.bottom / scale)]
            inv = [min(max(b, 0), 20) for b in inv]
        else:
            inv = [0, 0, 0, 0]
        return inv, (wr.right - wr.left - cr.right, wr.bottom - wr.top - cr.bottom)

    def place(hwnd, x, y, w, h):
        """Visible frame at (x, y), size w x h."""
        (l, t, r, b), _ = borders(hwnd)
        user32.SetWindowPos(hwnd, None, x - l, y - t, w + l + r, h + t + b, SWP_NOZORDER | SWP_NOACTIVATE)

    placed = {}
    cam_w = 0
    if camera is not None and camera_aspect:
        (l, t, r, b), (fw, fh) = borders(camera)
        client_h = H - (fh - t - b)                       # visible frame as tall as the work area
        cam_w = round(client_h * camera_aspect) + (fw - l - r)
        place(camera, x0 + W - cam_w, y0, cam_w, H)
        placed["hand cameras"] = (x0 + W - cam_w, y0, cam_w, H)
    place(bullet, x0, y0, W - cam_w, H)
    placed["3D view"] = (x0, y0, W - cam_w, H)
    print("windows: " + ", ".join(f"{k} {w} x {h} px at x = {x}" for k, (x, y, w, h) in placed.items())
          + f" (screen work area {W} x {H} px)")
    return placed


def _own_windows(user32, wt):
    """Visible top-level windows of this process: {title: handle}."""
    pid, found = os.getpid(), {}

    @ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)
    def visit(hwnd, _):
        owner = wt.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(owner))
        if owner.value == pid and user32.IsWindowVisible(hwnd):
            n = user32.GetWindowTextLengthW(hwnd)
            buf = ctypes.create_unicode_buffer(n + 1)
            user32.GetWindowTextW(hwnd, buf, n + 1)
            found[buf.value] = hwnd
        return True

    user32.EnumWindows(visit, 0)
    return found
