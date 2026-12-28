#!/usr/bin/env python3
"""Convert planar YUV420 (I420) output from PSYS PG 156 into a viewable PPM image."""
import sys

if len(sys.argv) != 5:
    print(f"usage: {sys.argv[0]} <in.yuv> <width> <height> <out.ppm>", file=sys.stderr)
    sys.exit(1)

in_path, w, h, out_path = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
with open(in_path, "rb") as f:
    data = f.read()

y_sz = w * h
uv_sz = (w // 2) * (h // 2)
if len(data) < y_sz + 2 * uv_sz:
    print(f"error: file too small ({len(data)} < {y_sz + 2 * uv_sz})", file=sys.stderr)
    sys.exit(1)

Y = data[:y_sz]
U = data[y_sz:y_sz + uv_sz]
V = data[y_sz + uv_sz:y_sz + 2 * uv_sz]

rgb = bytearray(w * h * 3)
idx = 0
for r in range(h):
    yr = r * w
    uvr = (r >> 1) * (w // 2)
    for c in range(w):
        y = Y[yr + c]
        u = U[uvr + (c >> 1)] - 128
        v = V[uvr + (c >> 1)] - 128
        # BT.709 full/limited approximate conversion
        rv = int(y + 1.5748 * v)
        gv = int(y - 0.1873 * u - 0.4681 * v)
        bv = int(y + 1.8556 * u)
        rgb[idx]     = 0 if rv < 0 else (255 if rv > 255 else rv)
        rgb[idx + 1] = 0 if gv < 0 else (255 if gv > 255 else gv)
        rgb[idx + 2] = 0 if bv < 0 else (255 if bv > 255 else bv)
        idx += 3

with open(out_path, "wb") as f:
    f.write(f"P6\n{w} {h}\n255\n".encode("ascii"))
    f.write(rgb)
print(f"Wrote {out_path} ({w}x{h})")
