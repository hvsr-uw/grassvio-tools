"""Fit the 173701 three-check wind replay to a 16:9 slide."""

import argparse
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from PIL import Image, ImageDraw, ImageFont

FONT = Path("/usr/share/fonts/truetype/dejavu")
YELLOW = "#ffe157"
RED = "#ff766c"
PURPLE = "#e2a0ff"
BLUE = "#62cfff"


def make_panel(path, ransac):
    panel = Image.new("RGB", (320, 720), "#192523")
    draw = ImageDraw.Draw(panel)

    def text(x, y, label, size, *, bold=False, color="#f4faf7"):
        name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
        font = ImageFont.truetype(FONT / name, size)
        draw.multiline_text((x, y), label, font=font, fill=color, spacing=7)

    text(28, 72, "WIND REPLAY  ·  173701", 16, bold=True, color="#b1c8be")
    text(28, 127, "RANSAC\ngeometry\ncheck" if ransac else "Optical flow\nand temporal\nchecks",
         34, bold=True)
    rows = (("+", YELLOW, "Accepted", "18 shown"), ("×", BLUE, "Rejected", "1 shown")) if ransac else (
        ("+", YELLOW, "Passed both checks", "19 shown"),
        ("×", RED, "Failed temporal check", "13 shown"),
        ("◇", PURPLE, "Failed optical flow", "18 shown"),
    )
    for y, (symbol, color, title, count) in zip((294, 365, 436), rows):
        text(28, y-9, symbol, 31, bold=True, color=color)
        text(68, y, title, 18, bold=True)
        text(68, y+26, count, 16, color="#b1c8be")
    note = ("41 of 42 matches passed.\nReprojection threshold: 3 px." if ransac
            else "Colors show each track’s final\nresult over this replay window.")
    draw.line((28, 553, 292, 553), fill="#49605a", width=1)
    text(28, 573, note, 17, color="#b1c8be")
    panel.save(path)


def format_clip(source, output):
    probe = subprocess.check_output([
        "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
        "stream=width,height,avg_frame_rate:format=duration", "-of", "json", str(source),
    ])
    meta = json.loads(probe)
    stream, = meta["streams"]
    if (stream["width"], stream["height"], stream["avg_frame_rate"]) != (960, 888, "25/1") or (
        float(meta["format"]["duration"]) != 10
    ):
        raise ValueError("Expected the original 10-second, 960×888 wind replay")
    with TemporaryDirectory() as temp:
        flow, ransac = Path(temp) / "flow.png", Path(temp) / "ransac.png"
        make_panel(flow, False)
        make_panel(ransac, True)
        output.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run([
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", str(source),
            "-loop", "1", "-framerate", "25", "-i", str(flow),
            "-loop", "1", "-framerate", "25", "-i", str(ransac),
            "-filter_complex",
            "[0:v]crop=960:720:0:114,setsar=1[video];"
            "[1:v]trim=end_frame=175,setpts=PTS-STARTPTS[flow];"
            "[2:v]trim=end_frame=75,setpts=PTS-STARTPTS[ransac];"
            "[flow][ransac]concat=n=2:v=1:a=0[panel];"
            "[video][panel]hstack=inputs=2:shortest=1[out]",
            "-map", "[out]", "-r", "25", "-c:v", "libx264", "-crf", "19", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(output),
        ], check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    format_clip(args.source, args.output)
