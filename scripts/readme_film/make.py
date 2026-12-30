"""Makes the film at the top of README.md, docs/assets/intro.webp, and intro.mp4 in FOLDER:

    python scripts/readme_film/make.py FOLDER

Takes some hours without a graphics card, and goes on where it stopped. `motion` works out
the drive with this library, `scene.py` draws it, and here the captions are put on. Needs Rust,
ffmpeg, the font Inter, and `pip install bpy==5.3.1 pillow` (Python 3.13). The materials are
from https://ambientcg.com, CC0.
"""
import io
import json
import subprocess
import sys
import urllib.request
import zipfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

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


def captions(folder, out, motion):
    room, needs = motion["room"], motion["needs"]
    white, soft, red = (255, 255, 255), (205, 214, 224), (255, 128, 112)
    big, small, tiny = font("SemiBold", 33), font("Medium", 19), font("Medium", 14)
    says = [
        [("Two ramps lead upstairs. It takes the nearer one.", big, white, 462)],
        [
            (f"{room:.2f} m of room. The robot needs {needs:.2f} m.", big, red, 436),
            ("A sign hangs there that is not on its map.", small, soft, 484),
        ],
        [("So it goes round by the other ramp, by itself.", big, white, 34)],
        [("And is there.", big, white, 462)],
    ]
    out.mkdir(exist_ok=True)
    k = 0
    for shot, ((pictures, faster), lines) in enumerate(zip(json.loads((folder / "shots.json").read_text()), says)):
        for n in range(pictures):
            picture = shade(Image.open(folder / f"{k:04d}.png").convert("RGBA"), top=lines[0][3] < 270)
            # What is in the way is only known once the robot has seen it.
            late = 0.5 if shot == 1 else 0.1
            picture = write(picture, lines, ease((n / FPS - late) / 0.35))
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
            ("Where can your robot drive?", title, white, 176),
        ], ease((t - 0.2) / 0.4))
        picture = write(picture, [
            ("Drop your own 3D map on the page: where your robot can go, and what is in its way.", small, soft, 252),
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
