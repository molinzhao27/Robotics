"""Build an offline comparison directly from the recorded bidirectional trials."""

from __future__ import annotations

import hashlib
import json

from deskarm.geometry import ROOT


def summary(data):
    results = {}
    for radius in sorted({s["radius_mm"] for s in data["summary"]}):
        rows = [s for s in data["summary"] if s["radius_mm"] == radius]
        common = set.intersection(*(set(s["both_passed_g"]) for s in rows))
        failed = set.union(*(set(s["one_or_more_failed_g"]) for s in rows))
        g = max(common, default=0)
        if failed and min(failed) < g:
            raise ValueError("Show individual trials if the passing masses are discontinuous")
        peaks = [
            s["peak_nm"][1]
            for s in data["trials"]
            if s["object_g"] == g and s["radius_mm"] == radius
        ]
        results[radius] = (g, min(failed, default=None), rows[0]["lean_deg"], max(peaks, default=0))
    return results


def chart(data):
    results = summary(data)
    limit = data["torque_limits_nm"][1]
    scale = max(g for g, _, _, _ in results.values()) or 1
    rows = []
    for r, (g, failed, angle, peak) in results.items():
        next_test = f"{failed} g" if failed else "—"
        tilt = f" · {angle}°" if angle else ""
        rows.append(f"""<div class="line" role="row">
        <span role="cell">{r / 10:g} cm<small>{tilt}</small></span>
        <div class="bar" role="cell"><i aria-hidden="true" style="width:{g / scale:.3%}"></i><b>{g} g</b></div>
        <span class="extra" role="cell" data-failed="{next_test}" data-torque="{peak:.3f} N·m">{next_test}</span></div>""")
    m = len(data["trials"])
    return (
        TEMPLATE.replace("@ROWS@", "\n".join(rows))
        .replace("@N@", str(m))
        .replace("@LIMIT@", f"{limit:g}")
    )


TEMPLATE = """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Talon · Simulated transfers</title>
<style>
*{box-sizing:border-box}body{margin:0;color:var(--foreground,#21313b);font:14px/1.42 var(--font-sans,system-ui,sans-serif)}
main{max-width:790px;margin:0 auto;font-variant-numeric:tabular-nums}
p{margin:0}small,.muted,.head{color:var(--muted-foreground,#5b6874);font-size:12px}
.title{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:8px;margin:5px 0 10px}
.title strong{font-size:15px;font-weight:650}.choice{display:flex;gap:4px}
button{font:inherit;font-size:12px;padding:4px 9px;background:transparent;color:inherit;border-radius:var(--radius,6px);border:1px solid var(--border,#c5d0d3);cursor:pointer}
button[aria-pressed=true]{background:var(--secondary,#e7f2f0);color:var(--secondary-foreground,#15423a);font-weight:600}
.line{display:grid;grid-template-columns:99px 1fr 105px;gap:10px;align-items:center;height:36px}
.head{height:28px;border-bottom:1px solid var(--border,#cbd5dc);font-weight:550}
.bar{display:flex;gap:9px;align-items:center;padding-right:54px;min-width:0}
.bar i{background:var(--chart-2,#11786f);height:14px;flex-shrink:0;border-radius:0 3px 3px 0}
b{font-weight:650;white-space:nowrap}.extra{text-align:right}
.caption{border-top:1px solid var(--border,#cbd5dc);padding-top:8px;margin-top:3px}.muted{margin:3px 0 0}
@media(max-width:460px){.line{grid-template-columns:78px minmax(0,1fr) 88px;gap:5px;font-size:13px}.head{font-size:11px}.bar{gap:5px;padding-right:43px}.muted,small{font-size:11px}}
@media print{button{display:none}.bar i{print-color-adjust:exact}}
</style></head>
<body><main>
<div class="title"><strong>Simulated transfers · both grip settings</strong>
<div class="choice" aria-label="Last column" role="group"><button id="failed" aria-pressed="true">Next test</button><button id="torque" aria-pressed="false">Shoulder torque</button></div></div>
<div role="table" aria-label="Transfer tests by distance from the base axis">
<div class="line head" role="row"><span role="columnheader">Reach</span><span role="columnheader">Passed both ways</span><span class="extra" id="label" role="columnheader">Failed at</span></div>
@ROWS@
</div>
<div class="caption"><p class="muted" id="note" aria-live="polite">At least one transfer failed at the next heavier mass. A 20° wrist tilt was used at 50 cm.</p>
<p class="muted">@N@ trials with a 24 mm cube and a 60° turn. Bars show the heaviest mass that passed at both pad friction settings. Distances start at the base axis.
Real loads still need testing for flex, heat, grip and electrical limits.</p></div>
</main>
<script>
for (const button of document.querySelectorAll('button')) {
 button.onclick=()=>{
 const field=button.id;
 document.querySelectorAll('button').forEach(b=>b.setAttribute('aria-pressed',String(b===button)));
 document.querySelectorAll('[data-failed]').forEach(e=>e.textContent=e.dataset[field]);
 document.querySelector('#label').textContent=field==='failed'?'Failed at':'Peak torque';
 document.querySelector('#note').textContent=field==='failed'?'At least one transfer failed at the next heavier mass. A 20° wrist tilt was used at 50 cm.':'Peak shoulder torque at each passing mass. The model limits this joint to @LIMIT@ N·m. Very little margin remains beyond 40 cm.';
 };
}
</script></body></html>"""


def main():
    data = json.loads((ROOT / "sim/payload.json").read_text())
    if hashlib.sha256((ROOT / "sim/deskarm.xml").read_bytes()).hexdigest() != data["xml_sha256"]:
        raise ValueError("Run python -m deskarm.payload for the current model")
    out = ROOT / "output/Payload.html"
    out.write_text(chart(data))
    print(out)


if __name__ == "__main__":
    main()
