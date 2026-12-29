"""Puts pictures together to a moving WebP: webp.py FOLDER MILLISECONDS OUT.webp

Each picture for itself (kmax=1), which ffmpeg cannot do: what is only a change of the
one before leaves blocks in the dark.
"""

import sys
from pathlib import Path

from PIL import Image

folder, step, out = sys.argv[1:]
frames = [
    Image.open(p).convert("RGB").resize((960, 540), Image.LANCZOS)
    for p in sorted(Path(folder).glob("*.png"))
]
frames[0].save(
    out, save_all=True, append_images=frames[1:], duration=int(step), loop=0,
    quality=55, method=4, kmin=0, kmax=1,
)
