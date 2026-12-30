"""Draw out/reach.json (from `check reach`) as a small web page: python -m deskworld.reachmap"""

import json

from .check import OUT

data = json.loads((OUT / "reach.json").read_text())
r = data["yaws"]
names = {
    "0": "Facing you",
    "-45": "Turned 45° toward the arm",
    "-90": "Facing the arm",
    "-135": "Turned 135° toward the arm",
    "-180": "Facing away from you",
    "135": "Turned 135° away",
    "90": "Facing away from the arm",
    "45": "Turned 45° away",
}
order = ["0", "-45", "-90", "-135", "45", "90", "135", "-180"]
cells = []
for y in order:
    rows = r[y]
    full = sum(q[2] >= 0.999 for q in rows)
    g = ""
    for x, yy, f in rows:
        c = "full" if f >= 0.999 else "most" if f >= 0.9 else "no"
        g += f'<rect class="{c}" x="{x * 100 - 1 + 0.12:.2f}" y="{-yy * 100 - 1 + 0.12:.2f}" width="1.76" height="1.76"/>'
    ang = -float(y)
    icon = f'<svg class="ic" viewBox="-11 -11 22 22" aria-hidden="true"><g transform="rotate({ang})"><rect x="-7" y="-5" width="14" height="10" rx="1" class="lap"/><rect x="-7" y="-6.6" width="14" height="2.2" rx=".6" class="scr"/><rect x="-5" y="-3" width="10" height="3.4" class="keys"/></g></svg>'
    cells.append(
        f'<figure><figcaption>{icon}<span><b>{names[y]}</b><small>{full} spots reach every key</small></span></figcaption><svg viewBox="-9 -31 73 62" role="img" aria-label="{names[y]}: {full} laptop positions reach every key"><line x1="-6" x2="-6" y1="-31" y2="31" class="edge"/>{g}<circle cx="0" cy="0" r="4" class="arm"/></svg></figure>'
    )
html = f"""<style>
:root{{color-scheme:light;--foreground:#1c1c1e;--muted-foreground:#6b6b70;--chart-1:#2f6fde}}
body{{margin:24px auto;max-width:900px;padding:0 16px;font:13px system-ui;color:var(--foreground)}} .key{{display:flex;flex-wrap:wrap;gap:6px 18px;margin:0 0 12px;color:var(--muted-foreground)}}
.key i{{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:6px;vertical-align:-1px}}
.g{{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:16px 14px}} @media(max-width:560px){{.g{{grid-template-columns:repeat(2,minmax(0,1fr))}}}}
figure{{margin:0;min-width:0}} figcaption{{display:flex;gap:8px;align-items:center;min-height:44px;margin-bottom:4px}} figcaption b{{display:block;font-weight:600;line-height:1.25}} small{{color:var(--muted-foreground);font-size:12px}}
figure>svg{{width:100%;display:block}} .ic{{width:30px;height:30px;flex:none}}
.full{{fill:var(--chart-1)}} .most{{fill:var(--chart-1);opacity:.38}} .no{{fill:var(--foreground);opacity:.07}}
.arm{{fill:var(--foreground)}} .edge{{stroke:var(--muted-foreground);stroke-width:.5;stroke-dasharray:1.5 1.5}}
.lap{{fill:none;stroke:var(--foreground);stroke-width:.9}} .scr{{fill:var(--foreground)}} .keys{{fill:var(--foreground);opacity:.35}}
</style>
<div class="key"><span><i style="background:var(--chart-1)"></i>Every letter, space and return in reach</span><span><i style="background:var(--chart-1);opacity:.38"></i>At least 90%</span><span><i style="background:var(--foreground);opacity:.12"></i>Fewer</span><span><i style="background:var(--foreground);border-radius:50%"></i>Arm base, on the desk's left edge</span></div>
<div class="g">{"".join(cells)}</div>
<p style="color:var(--muted-foreground);margin:12px 0 0">Each square is one position for the centre of the MacBook, 2 cm apart, seen from above with you at the bottom. The laptop has to fit on the desk. Of all {data['total']} placements tried, every 15°, {data['full']} reach every key.</p>"""
(OUT / "reach.html").write_text("<!doctype html><html><body>" + html + "</body></html>")
