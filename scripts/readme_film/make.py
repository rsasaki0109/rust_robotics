"""Makes the film at the top of README.md, docs/assets/intro.webp, and intro.mp4 in FOLDER:

    python scripts/readme_film/make.py FOLDER

Takes some hours without a graphics card, and goes on where it stopped. `motion` works out
what the robot does with this library, `scene.py` draws it, and here the captions and the
displays of lidar, plan and control are put on. Needs Rust,
ffmpeg, the font Inter, and `pip install bpy==5.3.1 pillow` (Python 3.13). The materials are
from https://ambientcg.com, CC0.
"""
import io
import json
import math
import subprocess
import sys
import urllib.request
import zipfile
from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
FPS = 15
MATERIALS = """Concrete034 PaintedPlaster017 CorrugatedSteel005 Cardboard004 Planks037A
Rubber004""".split()
FONTS = "/usr/share/fonts/opentype/inter/"
# Seconds of the card at the end.
CARD = 3.2


def materials(folder):
    for name in MATERIALS:
        if (folder / name).exists():
            continue
        url = f"https://ambientcg.com/get?file={name}_1K-JPG.zip"
        request = urllib.request.Request(url, headers={"User-Agent": "curl/8"})
        packed = zipfile.ZipFile(io.BytesIO(urllib.request.urlopen(request).read()))
        (folder / name).mkdir(parents=True)
        for path in packed.namelist():
            kind = Path(path).stem.split("_")[-1]
            if path.endswith(".jpg") and kind in ("Color", "NormalGL", "Roughness"):
                (folder / name / Path(path).name).write_bytes(packed.read(path))


def font(name, size):
    return ImageFont.truetype(f"{FONTS}Inter-{name}.otf", size)


def ease(q):
    q = min(1, max(0, q))
    return q * q * (3 - 2 * q)


def write(picture, lines, share):
    """Lines of (text, font, colour, y) from the left, coming up out of nothing."""
    layer = Image.new("RGBA", picture.size)
    draw = ImageDraw.Draw(layer)
    for text, kind, color, y in lines:
        draw.text((44, y + 10 * (1 - share)), text, font=kind, fill=(*color, round(255 * share)))
    return Image.alpha_composite(picture, layer)


def shade(picture, top):
    """Darker towards the bottom, or the top, for the captions."""
    w, h = picture.size
    column = Image.new("L", (1, h))
    for y in range(h):
        column.putpixel((0, y), round(205 * ease(((1 - y / h if top else y / h) - 0.62) / 0.36)))
    dark = Image.new("RGBA", (w, h), (6, 9, 14, 255))
    dark.putalpha(column.resize((w, h)))
    return Image.alpha_composite(picture, dark)


# Of the small displays over the pictures: their size, and how much larger they are drawn at first.
INSET, FINE = (176, 128), 3
LOW, MIDDLE, HIGH = (70, 110, 255), (60, 220, 190), (250, 225, 90)
WAY, HAND, LANDING = (255, 236, 140), (255, 120, 200), (120, 255, 130)
ASKED, DONE = (255, 176, 80), (110, 190, 255)


def inset():
    """An empty display, and what to draw on it with."""
    w, h = (FINE * n for n in INSET)
    image = Image.new("RGBA", (w, h))
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((0, 0, w - 1, h - 1), 7 * FINE, fill=(8, 11, 17, 215))
    return image, draw


def finish(image, draw, name):
    draw.text((8 * FINE, 5 * FINE), name, font=font("Medium", 11 * FINE), fill=(215, 222, 230))
    return image.resize(INSET, Image.LANCZOS)


def by_height(share):
    share = min(1, max(0, share))
    a, b = (LOW, MIDDLE) if share < 0.5 else (MIDDLE, HIGH)
    q = 2 * share - (share >= 0.5)
    return tuple(round(x + q * (y - x)) for x, y in zip(a, b))


def lidar_and_plan(motion, k):
    """From above, the robot in the middle looking up."""
    image, draw = inset()
    m = motion["moments"][k]
    x, y, z, qw, qx, qy, qz = m["body"]
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    sin, cos = math.sin(yaw), math.cos(yaw)
    scale = FINE * INSET[0] / 9

    def place(p):
        dx, dy = p[0] - x, p[1] - y
        return (FINE * INSET[0] / 2 - (dy * cos - dx * sin) * scale,
                FINE * INSET[1] / 2 - (dx * cos + dy * sin) * scale)

    def dot(p, r, color):
        u, v = place(p)
        draw.ellipse((u - r, v - r, u + r, v + r), fill=color)

    for p in motion["scans"][k // 4]:
        up = p[2] - z
        color = by_height(up / 1.8)
        dot(p, 1.6, tuple(round(0.45 * c) for c in color) if up < 0.08 else color)
    way = [place(p) for p in motion["ways"][m["way"]]]
    if len(way) > 1:
        draw.line(way, fill=HAND if m["hand"] else WAY, width=2 * FINE, joint="curve")
    corners = [(0.33, 0.12), (0.33, -0.12), (-0.33, -0.12), (-0.33, 0.12), (0.33, 0.12)]
    draw.line([place((x + a * cos - b * sin, y + a * sin + b * cos)) for a, b in corners],
              fill=(255, 255, 255), width=2 * FINE)
    for p in m["steps"]:
        if p:
            dot(p, 2.4 * FINE, LANDING)
    # Rounded again, where points went over the corners.
    mask = Image.new("L", image.size)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, image.width - 1, image.height - 1), 7 * FINE, fill=255)
    image.putalpha(ImageChops.darker(image.getchannel("A"), mask))
    return finish(image, draw, "lidar and plan")


def control(motion, k):
    """The last seconds: speeds that were asked for and done, and the feet on the ground."""
    image, draw = inset()
    w, h = (FINE * n for n in INSET)
    left, right, back = 8 * FINE, w - 8 * FINE, 160
    moments = motion["moments"]
    first = max(0, k - back)

    def at(n):
        return right - (k - n) / back * (right - left)

    for row, most in enumerate((0.6, 1.2)):
        middle = (38 + 32 * row) * FINE
        draw.line((left, middle, right, middle), fill=(70, 80, 95), width=FINE)
        for which, color, width in ((0, ASKED, 4), (2, DONE, 1.5)):
            line = [(at(n), middle - max(-1, min(1, moments[n]["speeds"][which + row] / most)) * 13 * FINE)
                    for n in range(first, k + 1)]
            if len(line) > 1:
                draw.line(line, fill=color, width=round(width * FINE), joint="curve")
    for foot in range(4):
        top = (90 + 8 * foot) * FINE
        for n in range(first, k):
            if moments[n]["steps"][foot] is None:
                draw.rectangle((at(n), top, at(n + 1), top + 6 * FINE), fill=(76, 160, 86))
    small = font("Medium", 9 * FINE)
    draw.text((right, 6 * FINE), "asked", font=small, fill=ASKED, anchor="ra")
    draw.text((right - 32 * FINE, 6 * FINE), "done", font=small, fill=DONE, anchor="ra")
    return finish(image, draw, "speed, turn, feet")


def captions(folder, out, motion):
    white, soft = (255, 255, 255), (205, 214, 224)
    big, small, tiny = font("SemiBold", 33), font("Medium", 19), font("Medium", 14)
    says = [
        ("Fetch the box from upstairs.", "It walks to the lift and presses the button."),
        ("It rides up.", "The lift is sooner than the stairs, from there."),
        ("It opens the door.", "Body and arm are planned together, so it steps back and round as the door turns."),
        ("It takes the box.", "And finds by itself where to stand for that."),
        ("Down it takes the stairs.", "They are sooner now. Each foot looks for its place on the step."),
        ("Done.", "Nothing was touched that was not to be touched."),
    ]
    says = [[(title, big, white, 436), (more, small, soft, 484)] for title, more in says]
    out.mkdir(exist_ok=True)
    k = 0
    for (pictures, faster, begin), lines in zip(json.loads((folder / "shots.json").read_text()), says):
        for n in range(pictures):
            picture = shade(Image.open(folder / f"{k:04d}.png").convert("RGBA"), top=False)
            picture = write(picture, lines, ease((n / FPS - 0.1) / 0.35))
            moment = round((begin + n / FPS * faster) / motion["dt"])
            for at, display in enumerate((lidar_and_plan, control)):
                picture.alpha_composite(display(motion, moment), (24 + at * (INSET[0] + 10), 22))
            label = f"simulation, {faster:.0f}x speed"
            layer = Image.new("RGBA", picture.size)
            draw = ImageDraw.Draw(layer)
            left, top, right, bottom = draw.textbbox((926, 26), label, font=tiny, anchor="ra")
            draw.rounded_rectangle((left - 9, top - 6, right + 9, bottom + 6), 7, fill=(6, 9, 14, 170))
            draw.text((926, 26), label, font=tiny, fill=white, anchor="ra")
            picture = Image.alpha_composite(picture, layer)
            picture.convert("RGB").save(out / f"{k:04d}.png")
            k += 1
    last = Image.open(folder / f"{k - 1:04d}.png").convert("RGBA")
    title, url = font("Bold", 50), font("SemiBold", 21)
    for n in range(round(CARD * FPS)):
        t = n / FPS
        dark = Image.new("RGBA", last.size, (6, 9, 14, round(205 * ease(t / 0.4))))
        picture = write(Image.alpha_composite(last, dark), [
            ("Up, in, and back with it.", title, white, 176),
        ], ease((t - 0.2) / 0.4))
        picture = write(picture, [
            ("Stairs, lifts, doors and arms: ways and motions from one Rust library, with or without ROS.", small, soft, 252),
            ("RustRobotics   rsasaki0109.github.io/rust_robotics", url, (120, 190, 255), 306),
        ], ease((t - 0.5) / 0.4))
        picture.convert("RGB").save(out / f"{k:04d}.png")
        k += 1


def main():
    work = Path(sys.argv[1]).resolve()
    frames, film = work / "frames", work / "film"
    materials(work / "assets")
    motion = work / "motion.json"
    if not motion.exists():
        run = ["cargo", "run", "--release", "--manifest-path", HERE / "motion/Cargo.toml", "--target-dir", work / "target"]
        motion.write_bytes(subprocess.run(run, check=True, stdout=subprocess.PIPE).stdout)
    subprocess.run([sys.executable, HERE / "scene.py", work / "assets", motion, frames], check=True)
    captions(frames, film, json.loads(motion.read_text()))
    subprocess.run(
        ["ffmpeg", "-v", "error", "-y", "-framerate", str(FPS), "-i", film / "%04d.png", "-pix_fmt", "yuv420p",
         "-crf", "18", "-preset", "slow", "-movflags", "+faststart", work / "intro.mp4"], check=True)
    # Each picture for itself (kmax=1): what is only a change of the one before leaves blocks.
    pictures = [Image.open(p).convert("RGB") for p in sorted(film.glob("*.png"))]
    pictures[0].save(
        ROOT / "docs/assets/intro.webp", save_all=True, append_images=pictures[1:],
        duration=round(1000 / FPS), loop=0, quality=55, method=4, kmin=0, kmax=1)


if __name__ == "__main__":
    main()
