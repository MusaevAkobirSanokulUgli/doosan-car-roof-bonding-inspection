"""Capture only this Isaac Sim process's native X11 application window."""

import os, re, subprocess
import numpy as np
from geometry import ROOT
from isaacsim.core.utils.viewports import set_camera_view


def kit_window():
    # Never fall back to capturing an entire display.
    tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
    for line in tree.splitlines():
        if "Isaac Sim Python" not in line:
            continue
        match = re.search(r"0x[0-9A-Fa-f]+", line)
        if not match:
            continue
        window = match[0]
        pid = subprocess.check_output(
            ["xprop", "-id", window, "_NET_WM_PID"], text=True
        )
        if pid.strip().endswith("= " + str(os.getpid())):
            return window
    raise RuntimeError(
        "Own Isaac Sim Python X11 window unavailable. No capture started."
    )


from PIL import Image, ImageFont, ImageDraw
from functools import lru_cache
import signal, cv2, textwrap

BG = "#091923"
BOX = "#102837"
INK = "#F4F8FA"
SOFT = "#A1BBC9"
MINT = "#5DE2BC"
AMBER = "#FFB865"


@lru_cache(None)
def font(size, bold):
    return ImageFont.truetype(
        "/usr/share/fonts/truetype/dejavu/DejaVuSans"
        + ("-Bold" if bold else "")
        + ".ttf",
        size,
    )


def label(im, x, y, words, size=19, color=INK, bold=False, limit=None):
    dr = ImageDraw.Draw(im)
    while limit and size > 11 and dr.textlength(words, font(size, bold)) > limit:
        size -= 1
    dr.text((x, y), words, font=font(size, bold), fill=color, anchor="lt")


def fit(frame, w, h):
    return Image.fromarray(cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA))


class Recorder:
    def __init__(self, s):
        self.capture = self.movie = None
        self.screen = s.args.screen
        self.folder = s.out / "videos"
        self.name = "25   /   WHEEL SERVICE" if s.shop else "24   /   BODY ASSEMBLY"
        base = ["ffmpeg", "-nostdin", "-y", "-loglevel", "error"]
        encode = [
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "veryfast",
            "-threads",
            "4",
            "-crf",
            "18",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
        ]
        if self.screen:
            from kit_panels import panels

            self.side, self.strip = panels()
            self.update(s)
            s.render(10)
            win = kit_window()
            self.capture = subprocess.Popen(
                base
                + [
                    "-f",
                    "x11grab",
                    "-window_id",
                    win,
                    "-draw_mouse",
                    "0",
                    "-framerate",
                    "12",
                    "-i",
                    os.environ["DISPLAY"],
                ]
                + encode
                + [str(self.folder / "IsaacSim_Vision.mp4")]
            )
            print("CAPTURE", win, os.getpid(), flush=True)
        if s.args.record:
            self.movie = subprocess.Popen(
                base
                + [
                    "-f",
                    "rawvideo",
                    "-pix_fmt",
                    "rgb24",
                    "-s",
                    "1752x896",
                    "-r",
                    "18",
                    "-i",
                    "pipe:0",
                ]
                + encode
                + [str(self.folder / "Cycle.mp4")],
                stdin=subprocess.PIPE,
            )

    def update(self, s):
        rgb = s.cam.get_rgba()[:, :, :3]
        focus = s.scan_img if s.scan_img is not None else rgb
        if s.shop:
            focus = focus[336:624, 288:672]
        side = Image.new("RGB", (472, 896), BG)
        d = ImageDraw.Draw(side)
        accent = AMBER if s.alert else MINT
        label(side, 24, 23, self.name, 20, accent, True)
        label(side, 379, 25, f"0{s.progress} / 08", 16, SOFT, True)
        for i in range(8):
            d.rectangle(
                (24 + i * 54, 63, 72 + i * 54, 67), accent if s.progress > i else BOX
            )
        label(side, 24, 94, s.title, 31, INK, True, 425)
        for j, line in enumerate(textwrap.wrap(s.desc, 39)):
            label(side, 24, 143 + j * 24, line, 19, SOFT, False, 423)
        label(
            side,
            24,
            232,
            "LAST INSPECTION" if s.scan_img is not None else "SENSOR PREVIEW",
            16,
            accent,
            True,
        )
        label(side, 339, 232, s.thumb, 16, INK, True)
        side.paste(fit(focus, 424, 318), (24, 262))
        for i, (key, value) in enumerate(s.rows):
            y = 601 + i * 54
            d.rectangle((24, y, 448, y + 48), BOX)
            label(side, 37, y + 15, key, 18, SOFT)
            label(side, 217, y + 15, value, 18, accent if i == 2 else INK, True, 220)
        label(side, 24, 791, "TCP   /   WORLD FRAME   ·   mm", 15, SOFT, True)
        for i, bot in enumerate(s.arms):
            x, y, z = bot.tip() * 1000
            label(
                side,
                24,
                821 + 28 * i,
                f"{bot.n}     {x:+.1f}     {y:+.1f}     {z:+.1f}",
                17,
                INK,
                False,
                426,
            )
        if self.screen:
            img = Image.new("RGB", (1077, 287), BG)
            dep = s.zz.get_data()
            if s.shop:
                rgb = rgb[120:840]
                dep = dep[120:840]
            gray = np.clip(
                (np.nan_to_num(dep, nan=4) - 0.8) / (1.25 if s.shop else 2.15), 0, 1
            )
            heat = cv2.applyColorMap(
                (255 - 255 * gray).astype("uint8"), cv2.COLORMAP_TURBO
            )[:, :, ::-1]
            for i, (name, fr) in enumerate(
                [
                    ("LIVE   /   RGB", rgb),
                    ("OPTICAL DEPTH   /   m", heat),
                    ("LAST INSPECTION", focus),
                ]
            ):
                x = 15 + 355 * i
                label(img, x, 10, name, 15, MINT if i != 1 else SOFT, True)
                img.paste(fit(fr, 328, 246), (x, 34))
            self.side.set(side)
            self.strip.set(img)
        if self.movie:
            img = Image.new("RGB", (1752, 896), BG)
            img.paste(side, (1280, 0))
            img.paste(Image.fromarray(s.studio.get_rgba()[:, :, :3]), (0, 79))
            label(img, 27, 26, "AUTOMOTIVE    /    PHYSICAL AI", 23, MINT, True)
            label(img, 915, 28, "ISAAC SIM 4.5    •    DOOSAN M1013", 18, SOFT, True)
            label(
                img,
                27,
                832,
                f"SIM   {s.step / 240:05.2f} s     /     1.5×",
                21,
                SOFT,
                True,
            )
            label(img, 358, 831, s.desc, 22, INK, False, 895)
            self.movie.stdin.write(img.tobytes())

    def close(self):
        if self.capture:
            self.capture.send_signal(signal.SIGINT)
            rc = self.capture.wait(timeout=45)
            self.side.close()
            self.strip.close()
            if rc not in (0, 255):
                raise RuntimeError("X11 recording failed")
        if self.movie:
            self.movie.stdin.close()
            if self.movie.wait(timeout=45):
                raise RuntimeError("Movie encoding failed")
