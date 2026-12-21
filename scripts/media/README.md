# Media pipeline

How photos and videos get from a phone, a screencast or the NAS into the book.

| script | does |
|---|---|
| `blur_faces.py IN OUT [--box x,y,w,h] --sheet S.jpg` | detects faces (OpenCV YuNet) in a photo or video and blurs them; `--sheet` writes a contact sheet with every blurred region outlined |
| `photo.py IN OUT.webp [--max 1600] [--crop x,y,w,h]` | photo or screenshot to WebP, upright, bounded size, **all metadata dropped** (EXIF GPS, phone serial, time) |
| `video.sh IN OUT.webm [--ss --to --speed --width --fps --crf --crop --audio]` | trim, speed up, scale, two-pass VP9 WebM, muted by default; also writes `OUT.poster.webp` |

The Python scripts carry their dependencies inline (`uv run --script`); the YuNet model
downloads to `tmp/models/` on first use.

## Rules

1. **Faces of students are blurred.** Run `blur_faces.py` on every photo and phone
   video that shows people, then **look at the `--sheet`** before using the output: the
   detector misses faces (far away, masked, turned) and `--box` covers those. Do not run
   it on screencasts — it fires on UI elements and smears panels.
2. **No metadata leaves the machine.** Every still goes through `photo.py`.
3. **Check screenshots for usernames and hostnames** in window titles, prompts and paths.
4. **Size.** A file committed here stays under ~5 MB. Anything larger goes to the
   book repository's `media` GitHub release and the page embeds the release URL:

    ```html
    <video ... poster="../../figures/labs/x/clip.poster.webp">
      <source src="https://github.com/NEWSLabNTU/AutoSDV-book/releases/download/media/clip.webm" type="video/webm">
    </video>
    ```

   Every mike version on gh-pages is a full copy of the site, so a binary in the repo
   costs its size once per published version.
5. **WebM/WebP/SVG only** in `src/`: the `exclude` plugin in `mkdocs.yml` serves
   md/svg/png/gif/jpg/webp/webm and silently drops other types.

## Typical runs

```bash
# a phone photo with people in it
scripts/media/blur_faces.py IMG_1234.jpg tmp/x.blur.png --sheet tmp/x.sheet.jpg
scripts/media/photo.py tmp/x.blur.png src/figures/labs/lab3/corridor.webp

# a phone video with people in it: blur to a lossless intermediate, then encode
scripts/media/blur_faces.py clip.mp4 tmp/clip.blur.mkv --sheet tmp/clip.sheet.jpg
scripts/media/video.sh tmp/clip.blur.mkv src/figures/labs/lab3/clip.webm --ss 3 --to 40 --speed 2

# a screencast
scripts/media/video.sh screencast.mp4 src/figures/labs/lab3/walkthrough.webm --fps 15 --crf 38
```

## ffmpeg on hosts with Lucid's ArenaSDK

`/etc/ld.so.conf.d/Arena_SDK.conf` puts ArenaSDK's own libavcodec/libavutil ahead of the
system's, and the system ffmpeg then fails with `undefined symbol
av_timecode_make_smpte_tc_string2`. Prefix the commands with the system library
directory:

```bash
export LD_LIBRARY_PATH=/lib/aarch64-linux-gnu   # x86_64: /lib/x86_64-linux-gnu
```
