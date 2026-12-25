"""Compose synchronized 30 fps files exported by recording/export.py."""
import csv
from pathlib import Path
import subprocess
import sys
from PIL import Image, ImageDraw, ImageFont

root = Path(sys.argv[1])
with (root / "sync.csv").open() as src:
    frames = sum(1 for _ in csv.DictReader(src))
font = ImageFont.truetype("/System/Library/Fonts/SFNSMono.ttf", 36)
label = ImageFont.truetype("/System/Library/Fonts/SFNSMono.ttf", 22)
cmd = ["ffmpeg", "-nostdin", "-loglevel", "error", "-n"]
for name in ("front", "left", "right"):
    cmd.extend(["-i", str(root / (name + ".mp4"))])
cmd.extend(["-f","rawvideo","-pixel_format","rgb24","-s","1280x80","-r","30","-i","pipe:0",
            "-filter_complex",
            "[0:v]split=2[front][raw];[raw]crop=160:64:530:490,scale=400:160[zoom];"
            "[front][zoom]overlay=16:16[top];[1:v][2:v]hstack[bottom];"
            "[top][3:v][bottom]vstack=inputs=3:shortest=1[out]",
            "-map","[out]","-pix_fmt","yuv420p","-c:v","libx264","-crf","17",
            "-movflags","+faststart",str(root / "composite.mp4")])
with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
    for i in range(frames):
        frame = Image.new("RGB",(1280,80),"#112336")
        d = ImageDraw.Draw(frame)
        d.text((28,26),"LEFT WRIST",font=label,fill="white")
        d.text((1094,26),"RIGHT WRIST",font=label,fill="white")
        d.text((640,40),f"{i//1800:02}:{i//30%60:02}.{i%30*100//30:02}",anchor="mm",
               font=font,fill="#8ef7ce")
        proc.stdin.write(frame.tobytes())
    proc.stdin.close()
    if proc.wait():
        raise RuntimeError("Video export failed")
