#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["pillow>=10"]
# ///
"""A photo or screenshot as the book stores it: WebP, bounded size, no metadata.

    scripts/media/photo.py IN OUT.webp [--max 1600] [--quality 82] [--crop x,y,w,h]

Phone photos carry EXIF: the GPS position where they were taken, the phone's
model and serial, the time. None of it belongs on a public site, so nothing is
copied across; the orientation tag is applied to the pixels first, so the
picture still stands the right way up.

Faces are not this script's job: run blur_faces.py first on any picture that
shows people, and give its output here.
"""
import argparse

from PIL import Image, ImageOps


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("input")
    p.add_argument("output")
    p.add_argument("--max", type=int, default=1600, help="longest side in px")
    p.add_argument("--quality", type=int, default=82)
    p.add_argument("--crop", help="x,y,w,h in IN's (upright) pixels, applied before scaling")
    a = p.parse_args()

    img = ImageOps.exif_transpose(Image.open(a.input))
    img = img.convert("RGBA" if img.mode in ("RGBA", "LA", "P") else "RGB")
    if a.crop:
        x, y, w, h = (int(v) for v in a.crop.split(","))
        img = img.crop((x, y, x + w, y + h))
    img.thumbnail((a.max, a.max), Image.LANCZOS)
    # A fresh image object: no info dict, so no EXIF/XMP/ICC text rides along.
    clean = Image.frombytes(img.mode, img.size, img.tobytes())
    clean.save(a.output, "WEBP", quality=a.quality, method=6)
    print(f"{a.output}: {clean.size[0]}x{clean.size[1]}")


if __name__ == "__main__":
    main()
