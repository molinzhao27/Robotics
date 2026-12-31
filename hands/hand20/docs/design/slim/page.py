# /// script
# requires-python = ">=3.11"
# dependencies = ["pillow>=10.1"]
# ///
"""Compose the open view with its scale and write the inline preview page.

uv run page.py RENDER_DIR PAGE.html    images are embedded, no outside files
"""
import base64, io, json, sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFilter, ImageFont

R, page = Path(sys.argv[1]), Path(sys.argv[2])
M = json.loads((Path(__file__).parent / "measured.json").read_text())


def plan():
    """Back and palm, orthographic, one scale bar. 1 px is known from the camera."""
    a, b = (Image.open(R / f"plan_{k}.png").convert("RGB") for k in ("back", "palm"))
    w, h = a.size; cut = int(w * .06)
    a, b = a.crop((cut, 0, w - cut, h)), b.crop((cut, 0, w - cut, h))
    s = Image.new("RGB", (a.width + b.width, h)); s.paste(a, (0, 0)); s.paste(b, (a.width, 0))
    px = h / (215 * 1.06)                       # px per mm
    d = ImageDraw.Draw(s); f = ImageFont.load_default(size=int(h * .026))
    x, y, L = int(h * .045), int(h * .95), 50 * px
    d.line([(x, y), (x + L, y)], fill=(225, 226, 226), width=3)
    for q in (x, x + L): d.line([(q, y - 9), (q, y + 9)], fill=(225, 226, 226), width=3)
    d.text((x, y - int(h * .046)), "50 mm", fill=(225, 226, 226), font=f)
    s.save(R / "open.png")


def img(name, w, q=84, box=None, soft=0):
    im = Image.open(R / f"{name}.png").convert("RGB").crop(box) if box else Image.open(R / f"{name}.png").convert("RGB"); im = im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
    if soft: im = im.filter(ImageFilter.GaussianBlur(soft))     # knit finer than the screen grid would show as false ribs
    b = io.BytesIO(); im.save(b, "JPEG", quality=q, optimize=True, progressive=True)
    return f'src="data:image/jpeg;base64,{base64.b64encode(b.getvalue()).decode()}" width="{im.width}" height="{im.height}"'


plan()
s, r = M["slim"], M["reference"]; W = lambda t, k: f'{t["middle"][k][0]:.1f}'
rows = [("First bone", W(s, "first bone"), W(r, "first bone")), ("Middle joint", W(s, "PIP"), W(r, "PIP")),
        ("Last joint", W(s, "DIP"), W(r, "DIP")), ("Across the knuckles", s["knuckle breadth, zero pose"], r["knuckle breadth, zero pose"]),
        ("Wrist to fingertip", s["wrist to middle tip"], r["wrist to middle tip"])]
page.write_text(f'''<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>HAND20 Slim form study</title><style>
main{{max-width:728px;margin:0 auto;font:15px/1.5 var(--font-sans,system-ui,sans-serif);color:var(--foreground,#e8e8e8)}}
img{{display:block;width:100%;height:auto;border-radius:var(--radius,10px)}}
h1,h2{{font-weight:600;margin:0;line-height:1.25}} h1{{font-size:20px}} h2{{font-size:16px;margin-top:28px}}
p{{margin:4px 0 12px;color:var(--muted-foreground,#a3a6a8)}} .two{{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px}}
figure{{margin:0}} figcaption{{padding:8px 2px 0}} figcaption b{{display:block;font-weight:600}} figcaption span{{color:var(--muted-foreground,#a3a6a8)}}
table{{width:100%;border-collapse:collapse;margin-top:16px;font-variant-numeric:tabular-nums}}
th,td{{text-align:right;padding:8px 2px;border-bottom:1px solid var(--border,#3a3d40);font-weight:400}} th:first-child,td:first-child{{text-align:left}} thead th{{font-weight:600}}
</style></head><body><main>
<h1>HAND20 Slim</h1><p>Archived white-knit surface study using the Slim s0.1 envelopes.</p>
<img {img("hero", 1456, soft=.8)} alt="White knit robot hand, palm view, index finger and thumb open, ring and little finger curling">
<div class="two"><img {img("detail", 960, box=(330, 0, 1290, 1200))} alt="Close view of the dotted fingertip knit"><img {img("side", 960)} alt="Side view, with a thin wrist, small smooth nails and a relaxed curl"></div>
<h2>Open hand, to scale</h2><p>No ribs, seams or stitched lines. Only the knit gauge changes.</p>
<img {img("open", 1456, soft=1.0)} alt="Orthographic back and palm views with a 50 mm scale bar">
<h2>How slim it can get</h2><p>Same pose and camera. Where the motors sit sets the finger width.</p>
<div class="two"><figure><img {img("hero", 720, soft=1.0)} alt="Slim, current drives"><figcaption><b>Slim</b><span>Motors inside the finger joints</span></figcaption></figure>
<figure><img {img("reference", 720, soft=1.0)} alt="Slender version with narrower fingers"><figcaption><b>Slender</b><span>Form target with an unverified distal drive layout</span></figcaption></figure></div>
<table><thead><tr><th>Outer width, mm</th><th>Slim</th><th>Slender</th></tr></thead><tbody>
{"".join(f"<tr><td>{a}</td><td>{b}</td><td>{c}</td></tr>" for a, b, c in rows)}
</tbody></table><p style="margin-top:12px">Finger rows are the middle finger. Slim does not fully cover its motors yet: some corners stick out by up to 1.1 mm. For Slender, some motors would turn or move into the palm. It stays a goal until it is checked against real parts.</p>
</main></body></html>
''')
print(page, page.stat().st_size // 1024, "KB")
