"""Write dist/index.html, the page a person opens from Finder, then check the release.

    python3 delivery/build.py            (in hands/hand20, after everything else)
    python3 delivery/build.py --draft    (accepts gaps and says Draft on the page)

Indexes what exists. Copies, renders, slices and launches nothing. Also writes
dist/inventory.json and dist/SHA256SUMS. delivery/README.md has the paths.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import sys
from collections import Counter
from pathlib import Path
from urllib.parse import quote

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402
from common import HERE, INDEX, INVENTORY, MARKER, SUMS, load_config, match, sha256, walk  # noqa: E402
from pages import count_of, document, esc  # noqa: E402

STATES = {"pass": "Pass", "fail": "Fail", "not_run": "Not run"}


class Release:
    """Everything found on disk, and what still stands between it and a release."""

    def __init__(self, root: Path, config: dict):
        self.root, self.config = root, config
        self.dist = root / "dist"
        self.missing: list[str] = []
        self.working_poses: tuple[str, ...] = ()

    def need(self, text: str):
        if text not in self.missing:
            self.missing.append(text)

    def href(self, path: Path, fragment="") -> str:
        relative = Path(os.path.relpath(path, self.dist)).as_posix()
        return quote(relative + ("/" if path.is_dir() else "")) + fragment

    def shown(self, path: Path) -> str:
        return Path(os.path.relpath(path, self.dist)).as_posix() + ("/" if path.is_dir() else "")

    def read_json(self, path: Path):
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as error:
            self.need(f"{path.relative_to(self.root).as_posix()} cannot be read ({type(error).__name__})")
            return None

    def notes(self) -> dict:
        path = self.root / self.config["notes"]
        if not path.is_file():
            return {}
        notes = self.read_json(path) or {}
        base = notes.pop("extends", None)
        if base and (path.parent / base).is_file():
            notes = (self.read_json(path.parent / base) or {}) | notes
        return notes

    # ---- CAD exports

    def export(self, folder: Path, profile: str | None) -> dict | None:
        """One exported assembly, held to its own manifest."""
        path = folder / "manifest.json"
        name = folder.relative_to(self.root).as_posix()
        if not path.is_file():
            return None
        manifest = self.read_json(path)
        if not isinstance(manifest, dict):
            return None
        faults = []
        if manifest.get("schema") != "hand20.export.v1":
            faults.append("is not a hand20.export.v1 export")
        if manifest.get("profile") != profile:
            faults.append(f"is not the {profile or 'baseline'} hand")
        if manifest.get("diagnostic"):
            faults.append("is a diagnostic export")
        if manifest.get("errors"):
            faults.append(f"lists {len(manifest['errors'])} export errors")
        if manifest.get("pose") != "neutral":
            faults.append("is not in the neutral pose")
        if manifest.get("module") != "all":
            faults.append("holds only some modules")
        step = folder / str(manifest.get("step", "assembly.step"))
        if not step.is_file():
            faults.append("has no assembly STEP")
        parts = manifest.get("parts") or []
        stale = 0
        for part in parts:
            mesh = folder / str(part.get("stl", ""))
            stale += not mesh.is_file() or ("stl_sha256" in part and sha256(mesh) != part["stl_sha256"])
        if stale or not parts:
            faults.append(f"has {stale} STL files missing or changed" if parts else "lists no parts")
        for fault in faults:
            self.need(f"{name} {fault}")
        return {"folder": folder, "manifest": manifest, "faults": faults, "step": step,
                "parts": len(parts), "printed": sum(bool(p.get("printable")) for p in parts),
                "made": Counter(p.get("process") for p in parts)}

    # ---- Pictures

    def renders(self):
        """(one list per covering, lead images). Work images never reach the page."""
        config = self.config
        looks = {look["variant"]: [] for look in config["looks"]}
        lead, records = [], {}
        for path in match(self.root, config["renders"]):
            words = set(re.split(r"[^a-z]+", path.stem.lower()))
            if words & set(config["refused_render_words"]):
                self.need(f"{path.relative_to(self.root).as_posix()} is named as a work image")
                continue
            record = self.proven(path)
            if record is None:
                continue
            records[path] = record
            hits = [look["variant"] for look in config["looks"] if words & set(look["words"])]
            if len(hits) != 1:  # a line-up, or a view that belongs to no single covering
                lead.append(path)
            else:
                shown = {e.get("variant") for e in record["exports"]}
                if shown != {hits[0]}:
                    self.need(f"{path.relative_to(self.root).as_posix()}: render filename disagrees with render record exports")
                    continue
                looks[hits[0]].append(path)

        def rank(path):
            """Three-quarter views first, then the open hand, the resting one, the flat one."""
            record, poses = records[path], config["preferred_poses"]
            portrait = record.get("view") in config["preferred_render_words"]
            pose = record.get("pose")
            return (not portrait, poses.index(pose) if pose in poses else len(poses), path.name)

        for variant, images in looks.items():
            images.sort(key=rank)
            if images and records[images[0]].get("view") not in config["preferred_render_words"]:
                self.need(f"a three-quarter (portrait) render of {variant} in dist/renders/")
        lead.sort(key=rank)
        return looks, lead

    def proven(self, image: Path) -> dict | None:
        """The studio's record of a render. None keeps the image off the page."""
        name = image.relative_to(self.root).as_posix()
        sidecar = image.with_suffix(".json")
        record = self.read_json(sidecar) if sidecar.is_file() else None
        if not isinstance(record, dict) or record.get("schema") != "hand20.render.v1":
            self.need(f"{name} has no render record beside it, so which hand it shows is unknown")
            return None
        shown = record.get("exports") or []
        profile = self.config["profile"] or "baseline"
        if record.get("diagnostic"):
            self.need(f"{name} was rendered from a diagnostic export")
            return None
        if not shown or any(e.get("profile") != profile for e in shown):
            self.need(f"{name} does not show the {profile} hand")
            return None
        # Every pose shares one skeleton, so this catches posed renders of older joint axes.
        for export in shown:
            path = self.root / self.config["variants"] / str(export.get("variant")) / "manifest.json"
            current = (self.read_json(path) or {}).get("skeleton_sha256") if path.is_file() else None
            if current and export.get("skeleton_sha256") != current:
                self.need(f"{name} was rendered on older joint axes")
                return None
        # Posed renders come from exports that are not shipped, so only neutral ones can be matched.
        matched = record.get("pose") == "neutral" and self.config.get("match_render_models", True)
        for export in shown if matched else ():
            model = self.root / self.config["variants"] / str(export.get("variant")) / "assembly.glb"
            if model.is_file() and sha256(model) != export.get("glb_sha256"):
                self.need(f"{name} was rendered from an older {export['variant']} export")
        return record

    def viewer(self) -> Path | None:
        path = self.root / self.config["viewer"]
        name = self.config["viewer"]
        if not path.is_file():
            self.need(f"{name} (the 3D viewer)")
            return None
        text = path.read_text(encoding="utf-8", errors="replace")
        found = re.search(r'"schema":"hand20\.viewer\.v1","draft":(true|false)', text)
        # Only the baseline has separate transmission parts.
        if self.config["profile"] == "slim" and '"g":"transmission"' in text:
            self.need(f"{name} shows the baseline hand")
            return None
        if not found:
            self.need(f"{name} is not a HAND20 viewer build")
        elif found[1] == "true":
            self.need(f"{name} was built with --draft")
        elif not re.search(r'"schema":"hand20\.viewer\.v1","draft":false,"profile":"\w+","moves":"(audited|none)"', text):
            self.need(f"{name} has staged moves without a matching clearance audit")
        return path

    def working_viewer(self) -> Path | None:
        faults = []
        path, self.working_poses = check.working_viewer(self.root, self.config, faults)
        for fault in faults:
            self.need(fault)
        return path

    def library(self) -> dict | None:
        """What delivery/library.py put into dist/print/."""
        path = self.root / self.config["print_library"] / "MANIFEST.json"
        if not path.is_file():
            return None
        data = self.read_json(path)
        if not isinstance(data, dict) or data.get("schema") != "hand20.print-library.v1":
            self.need(f"{path.relative_to(self.root).as_posix()} is not a print library")
            return None
        return data

    def validation(self) -> list[dict]:
        folder = self.dist / "validation"
        path = folder / "summary.json"
        if not path.is_file():
            return []
        data = self.read_json(path)
        if not isinstance(data, dict) or data.get("schema") != "hand20.checks.v1":
            self.need("dist/validation/summary.json is not hand20.checks.v1")
            return []
        rows = []
        for row in data.get("checks", []):
            if not row.get("title") or row.get("status") not in STATES:
                self.need("dist/validation/summary.json has a check without a title or known status")
                continue
            file = folder / row["file"] if row.get("file") else None
            if file and not file.is_file():
                self.need(f"dist/validation/{row['file']} is named in summary.json but absent")
                file = None
            rows.append(dict(row, file=file))
        return rows

    # ---- File lists

    def listed(self, patterns: list[str]) -> list[Path]:
        if not self.config.get("source_links", True):
            patterns = [p for p in patterns if p.startswith("dist/")]
        files, seen = [], set()
        # Patterns are in order of preference: a released copy hides its identical source.
        for pattern in patterns:
            for path in match(self.root, [pattern]):
                key = (path.suffix.lower(), sha256(path))
                if path not in files and not (path.suffix.lower() == ".3mf" and key in seen):
                    seen.add(key)
                    files.append(path)
        return files


# ---- Page

def title(path: Path) -> str:
    if path.suffix.lower() == ".md":
        fenced = False
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            fenced ^= line.startswith("```")
            if not fenced and line.startswith("# "):
                text = re.sub(r"^HAND20\s*(•\s*)?", "", line[2:].strip()).replace("`", "").replace(" — ", ", ")
                return text[:1].upper() + text[1:]
    stem = path.stem.replace("_", " ")
    return stem[:1].upper() + stem[1:]


def named(release, path: Path) -> str:
    """The plain name in config.json, or the file's own title."""
    return release.config.get("names", {}).get(path.relative_to(release.root).as_posix()) or title(path)


def size(path: Path) -> str:
    value = path.stat().st_size
    for unit, step in (("GB", 1e9), ("MB", 1e6), ("kB", 1e3)):
        if value >= step:
            return f"{value / step:.1f} {unit}"
    return f"{value} B"


KINDS = {".md": "Notes", ".json": "Data", ".csv": "Table", ".xml": "Model", ".step": "STEP", ".stp": "STEP"}


def kind(path: Path) -> str:
    return KINDS.get(path.suffix.lower(), path.suffix[1:].upper())


def row(release, path: Path, name: str, detail="", note="") -> str:
    extra = f'<span class="note">{esc(note)}</span>' if note else ""
    if not detail:
        detail = f"{kind(path)}, {size(path)}" if path.suffix else size(path)
    return (f'<li><a href="{release.href(path)}" title="{esc(release.shown(path))}">'
            f'<span class="name">{esc(name)}{extra}</span><span class="size">{esc(detail)}</span></a></li>')


def drawing_note(path: Path) -> str:
    sidecar = path.with_suffix(".json")
    if path.suffix.lower() != ".pdf" or not sidecar.is_file():
        return ""
    try:
        status = json.loads(sidecar.read_text(encoding="utf-8")).get("status", "")
    except (ValueError, AttributeError):
        return ""
    return str(status).capitalize()


def view_name(path: Path, look: dict) -> str:
    """What differs from the card it sits on: 'Palm', not 'Balanced neutral palm'."""
    words = [w for w in path.stem.split("_") if w.lower() not in (*look["words"], "neutral", "slim")]
    text = " ".join(words) or path.stem
    return text[:1].upper() + text[1:]


def part_folders(release: Release, profile: str) -> str:
    """One row per folder of single-part STEP files, however many parts it holds."""
    base = release.root / release.config["parts"] / profile
    if not base.is_dir():
        return ""
    names = {look["variant"]: look["name"] for look in release.config["looks"]}
    rows = ""
    for folder in [base, *sorted(p for p in base.iterdir() if p.is_dir() and not p.name.startswith("."))]:
        label = "All parts" if folder == base else names.get(folder.name, title(folder))
        count = len(match(folder, ["*.step", "*.stp"] if folder == base else ["**/*.step", "**/*.stp"]))
        if count:
            rows += row(release, folder, f"{label}, part STEP files", count_of(count, "file"))
        if (folder / "manifest.json").is_file():
            rows += row(release, folder / "manifest.json", f"{label}, part manifest")
    return rows


def made(release: Release, counts: Counter) -> str:
    """What a set of parts asks of its builder: '15 printed, 29 machined'."""
    return ", ".join(f"{counts[key]} {words}" for key, words in release.config.get("made", []) if counts.get(key))


def assemblies(release: Release, exports: dict) -> str:
    """The whole-hand models as one table, a row per covering and a column per format."""
    shipped = [(look, exports[look["variant"]]) for look in release.config["looks"] if exports.get(look["variant"])]
    columns = []
    for label, key, default in (("STEP", "step", "assembly.step"), ("GLB", "glb", "assembly.glb"),
                                ("FreeCAD", "freecad", "assembly.FCStd"), ("Blender", "blend", "assembly.blend"),
                                ("STL parts", None, "stl"), ("Bill of materials", None, "bom.csv"),
                                ("Manifest", None, "manifest.json")):
        files = [e["folder"] / str(e["manifest"].get(key, default) if key else default) for _, e in shipped]
        if any(f.exists() for f in files):
            columns.append((label, files))
    body = ""
    for index, (look, export) in enumerate(shipped):
        cells = ""
        for label, files in columns:
            file = files[index]
            words = f"{export['printed']} printed" if file.name == "stl" else size(file) if file.is_file() else ""
            link = (f'<a href="{release.href(file)}" aria-label="{esc(look["name"])}, {esc(label)}, {esc(words)}">'
                    f'{esc(words)}</a>' if file.exists() else "")
            cells += f'<td data-label="{esc(label)}">{link}</td>'
        folder = export["folder"].relative_to(release.dist).as_posix()
        body += f'<tr><th scope="row">{esc(look["name"])}<small>{esc(folder)}/</small></th>{cells}</tr>'
    out = ""
    if body:
        head = "".join(f'<th scope="col">{esc(label)}</th>' for label, _ in columns)
        out += (f'<h3>Whole hand</h3><table class="cad"><thead><tr><th scope="col">Slim</th>{head}</tr></thead>'
                f"<tbody>{body}</tbody></table>")
        if any(e["made"].get("reference") for _, e in shipped):
            out += ('<p class="aside">Only the printed parts have STL files for printing. Reference bodies stand in for '
                    "bought parts and wires. They are not files to print or machine.</p>")
    passive = release.root / release.config["print_library"] / "2-passive-hand/assembled.step"
    if passive.is_file():
        out += ('<h3>Print-only hand</h3><ul class="files">'
                + row(release, passive, "Passive hand, assembled", note="Moved by hand. Not the motor hand") + "</ul>")
    return out


def print_library(release: Release, library: dict) -> str:
    folder = release.root / release.config["print_library"]
    left = {kit["id"]: kit for kit in library["kits"]}
    groups = [*release.config.get("print_groups", []), {"title": "More kits", "kits": None}]
    out = ""
    for group in groups:
        names = {k: left[k]["title"] for k in left} if group["kits"] is None else group["kits"]
        rows = ""
        for key, name in names.items():
            kit = left.pop(key, None)
            if kit:
                note = " · ".join(s for s in kit["status"] if s != "Sliced, not printed")
                rows += row(release, folder / kit["page"], name, count_of(len(kit["projects"]), "project"), note)
        if rows:
            note = f'<p class="aside">{esc(group["note"])}</p>' if group.get("note") else ""
            out += f'<div class="group"><h3>{esc(group["title"])}</h3>{note}<ul class="files">{rows}</ul></div>'
    return ('<p class="aside">Kobra X projects and STL files. Nothing here has been printed or measured yet.</p>'
            f'<a class="button" href="{release.href(folder / "index.html")}">Open the print kits</a>'
            f'<div class="groups">{out}</div>')


def listed_poses(page: str, key: str) -> str:
    """Pose names from the start of a Contour page, as in "Neutral, Graceful and Rest"."""
    found = re.search(rf'"{key}":\[([a-z_",]*)\]', page)
    names = [n.replace("_", " ").capitalize() for n in re.findall(r"[a-z_]+", found[1])] if found else []
    return " and ".join([", ".join(names[:-1]), names[-1]] if len(names) > 1 else names)


def contour(release: Release) -> str:
    """Another design altogether: its own files, kept away from the hand above."""
    config = release.config["contour"]
    folder = release.root / config["folder"]
    if not folder.is_dir():
        return ""
    tables = config.get("bom", [])  # current version first
    entries = sorted((p for p in folder.iterdir() if not p.name.startswith((".", "__"))),
                     key=lambda p: (p.is_dir(), p.suffix.lower() != ".md",
                                    tables.index(p.name) if p.name in tables else 0, p.name))
    rows = ""
    for path in entries:
        name = config["labels"].get(path.name, title(path))
        if path.is_file():
            rows += row(release, path, name)
        elif count := len(match(path, ["**/*"])):
            rows += row(release, path, name, count_of(count, "file"))
    if not rows:
        return ""
    out = f'<p class="kind">{esc(config.get("kind", ""))}</p><p class="warning">{esc(config["note"])}</p>'
    refused = set(release.config["refused_render_words"])
    pictures = [p for p in match(folder, ["renders/**/*.png", "renders/**/*.jpg", "renders/**/*.webp"])
                if not refused & set(re.split(r"[^a-z]+", p.stem.lower()))]
    leading = set(release.config["preferred_render_words"])
    pictures.sort(key=lambda p: (not leading & set(re.split(r"[^a-z]+", p.stem.lower())), p.name))
    if pictures:
        out += (f'<a class="shot" href="{release.href(pictures[0])}"><img src="{release.href(pictures[0])}" '
                'alt="Contour, rendered from its own CAD"></a>')
    if config.get("drive"):
        out += f'<p class="drive">{esc(config["drive"])}</p>'
    links = ""
    for file, (words, hint) in config.get("viewers", {}).items():
        path = folder / "viewer" / file
        if not path.is_file():
            continue
        # contour-fork.html must hold the fork version, so no link opens another version's parts.
        wanted = '"schema":"hand20.contour.viewer.v1","edition":{"id":"%s"' % path.stem.removeprefix("contour-")
        page = path.read_text(encoding="utf-8", errors="replace")
        if wanted not in page:
            release.need(f"{config['folder']}/viewer/{file} does not hold that Contour version")
            continue
        links += (f'<a href="{release.href(path)}"><span class="button{" quiet" if links else ""}">{esc(words)}</span>'
                  f'<small>{esc(hint)}</small></a>')
        # Offered only when the page really holds the fitted glove, and only for the poses it has.
        poses, unsure = (listed_poses(page, key) for key in ("glove_poses", "glove_unconfirmed"))
        if poses and config.get("glove"):
            said = f"Drawn in {poses}" + (f". Fit in {unsure} to be confirmed" if unsure else "")
            links += (f'<a href="{release.href(path)}#cover=glove"><span class="button quiet">{esc(config["glove"])}</span>'
                      f'<small>{esc(said)}</small></a>')
    if links:
        out += f'<nav class="open" aria-label="Contour in 3D">{links}</nav>'
    made_of = next((folder / name for name in config.get("bom", []) if (folder / name).is_file()), None)
    if made_of:
        totals = Counter()
        with made_of.open(encoding="utf-8", newline="") as stream:
            for line in csv.DictReader(stream):
                # Loose test pieces, such as the fit coupon, sit in the table but not in the hand.
                if line.get("bucket") in config.get("buckets", {}):
                    totals[line["bucket"]] += int(line.get("qty") or 0)
        words = ", ".join(f"{totals[k]} {name}" for k, name in config["buckets"].items() if totals[k])
        if words:
            out += f'<p class="made"><b>{count_of(sum(totals.values()), "part")}</b> {esc(words)}</p>'
    limits = "".join(f"<div><h3>{esc(t)}</h3><p>{esc(body)}</p></div>" for t, body in config.get("limits", []))
    if limits:
        out += f'<div class="limits">{limits}</div>'
    return f'{out}<h3>Contour files</h3><ul class="files">{rows}</ul>'


def working_hand_section(release: Release, working_viewer: Path | None = None,
                         has_library: bool = False, has_drawings: bool = False) -> str:
    """First-class exposed working hand (bare 412 + 4 removable cast cups = 416), distinct from the 4 looks."""
    wh_cfg = release.config.get("working_hand")
    if not isinstance(wh_cfg, dict) or not wh_cfg.get("folder"):
        return ""
    folder = release.root / wh_cfg["folder"]
    if not folder.is_dir():
        return ""
    export = release.export(folder, release.config["profile"])
    if export is None:
        return ""
    proof_path = folder / "working_hand.json"
    proof = release.read_json(proof_path) if proof_path.is_file() else None
    out = f'<p class="kind">{esc(wh_cfg.get("kind", ""))}</p>'
    if wh_cfg.get("warning"):
        out += f'<p class="warning">{esc(wh_cfg["warning"])}</p>'

    # Verified working-look hero + neutral renders (studio233) or fallback sheet.
    render_paths = []
    for rel in wh_cfg.get("renders", []):
        img = release.root / rel
        if img.is_file() and release.proven(img) is not None:
            render_paths.append(img)
    if render_paths:
        hero_img = render_paths[0]
        out += (f'<a class="shot" href="{release.href(hero_img)}"><img src="{release.href(hero_img)}" '
                'alt="Working hand (416 parts), rendered from CAD"></a>')
        if len(render_paths) > 1:
            more_r = "".join(f'<a href="{release.href(p)}">{esc(title(p))}</a>' for p in render_paths[1:])
            out += f'<nav class="more" aria-label="Working hand views">{more_r}</nav>'
    else:
        sheet_png = release.root / "dist/working/working_hand_sheet.png"
        if sheet_png.is_file():
            out += (f'<a class="shot" href="{release.href(sheet_png)}"><img src="{release.href(sheet_png)}" '
                    'alt="Working hand (416 parts) and middle finger side view, rendered from CAD"></a>')

    # Prioritized quick-open bar for the functional bare hand.
    quick_rows = []
    if working_viewer and working_viewer.is_file():
        quick_rows.append(row(release, working_viewer, "1. Open 416 motion viewer (3D, audited)",
                              note="R120 L8 416, offline"))
        if "pinch_index" in release.working_poses:
            quick_rows.append(
                f'<li><a href="{release.href(working_viewer, "#pose=pinch_index&view=wires")}">'
                f'<span>1b. Native pinch_index pose (416 viewer, wires on)</span>'
                f'<small>Deep link #pose=pinch_index&amp;view=wires</small></a></li>'
            )
        if "round_ok" in release.working_poses:
            quick_rows.append(
                f'<li><a href="{release.href(working_viewer, "#pose=round_ok&view=wires")}">'
                f'<span>1c. Round OK pose (416 viewer, wires on)</span>'
                f'<small>Deep link #pose=round_ok&amp;view=wires</small></a></li>'
            )
    quick_rows.append(row(release, export["step"], "2. Working hand STEP (R120 L8 416)",
                          note="412 bare + 4 cast cups"))
    w_glb = folder / str(export["manifest"].get("glb", "assembly.glb"))
    if w_glb.is_file():
        quick_rows.append(row(release, w_glb, "2b. Working hand GLB (R120 L8 416)",
                              note="Static 3D mesh, offline"))
    a2_cfg = wh_cfg.get("a2_relief") if isinstance(wh_cfg.get("a2_relief"), dict) else {}
    a2_folder = release.root / a2_cfg["folder"] if a2_cfg.get("folder") else None
    a2_export = release.export(a2_folder, release.config["profile"]) if (a2_folder and a2_folder.is_dir()) else None
    if a2_export:
        quick_rows.append(row(release, a2_export["step"], "3. Revised A2 little-cup trial STEP (416)",
                              note="415 unchanged + trimmed little cup; independent loaded test required"))
    wh_film_cfg = wh_cfg.get("film") if isinstance(wh_cfg.get("film"), dict) else {}
    wh_film_path = release.root / wh_film_cfg["file"] if wh_film_cfg.get("file") else None
    if wh_film_path and wh_film_path.is_file():
        quick_rows.append(row(release, wh_film_path, "4. Motion video (1440p MP4)",
                              note="Kinematic playback only; pinch is pre-contact"))
    blend_path = release.root / wh_cfg["blend"] if wh_cfg.get("blend") else None
    if blend_path and blend_path.is_file():
        quick_rows.append(row(release, blend_path, "5. Animated native Blender (.blend)",
                              note="15 deforming looms; R120 L8 416"))
    w_blend_path = release.root / wh_cfg["white_blend"] if wh_cfg.get("white_blend") else None
    if w_blend_path and w_blend_path.is_file():
        quick_rows.append(row(release, w_blend_path, "5b. Warm-white native Blender (.blend)",
                              note="Warm-white structural finish; R120 L8 416"))
    fcstd_path = release.root / wh_cfg["freecad"] if wh_cfg.get("freecad") else None
    if fcstd_path and fcstd_path.is_file():
        quick_rows.append(row(release, fcstd_path, "6. Editable FreeCAD pose assembly (.FCStd)",
                              note="R120 L8 pose assembly"))
    for idx_i, rel_i in enumerate(wh_cfg.get("intake_files", [])):
        ip = release.root / rel_i
        if ip.is_file():
            quick_rows.append(row(release, ip, f"7{'' if idx_i == 0 else 'b'}. {named(release, ip)}",
                                  note="Unpowered 1-sample supplier intake"))
    if quick_rows:
        out += f'<h3>Start with the working hand</h3><ul class="files">{"".join(quick_rows)}</ul>'
    yoke_cfg = wh_cfg.get("yoke_r120") if isinstance(wh_cfg.get("yoke_r120"), dict) else {}
    yoke_rows = []
    if yoke_cfg.get("machining_step"):
        ym = release.root / yoke_cfg["machining_step"]
        if ym.is_file():
            yoke_rows.append(row(release, ym, "R120 L8 CMC yoke machining STEP (17-4PH H900, qty 1)",
                                 note="Sole changed metal part; one-piece machined STEP"))
    if yoke_cfg.get("surrogate_stl"):
        ys = release.root / yoke_cfg["surrogate_stl"]
        if ys.is_file():
            yoke_rows.append(row(release, ys, "R120 L8 CMC yoke UNPOWERED fit-only surrogate (STL, mm)",
                                 note="UNPOWERED FIT-ONLY — NO LOADING; strictly excluded from Kit 8"))
    if yoke_cfg.get("surrogate_3mf_glob"):
        for y3 in release.listed([yoke_cfg["surrogate_3mf_glob"]]):
            yoke_rows.append(row(release, y3, f"R120 L8 CMC yoke UNPOWERED fit-only slice ({y3.name})",
                                 note="UNPOWERED FIT-ONLY — NO LOADING; strictly excluded from Kit 8"))
    if yoke_rows:
        out += ('<div id="yoke-r120"><h3>R120 L8 CMC yoke (machining STEP &amp; UNPOWERED fit-only surrogate)</h3>'
                '<p class="warning">Separate from Kit 8 (8-slim-powered-parts): the 17-4PH H900 STEP is for '
                'metal machining only; the UNPOWERED surrogate is for cold dry-fit checking ONLY — never load, '
                'power, or mix into production print kits.</p>'
                f'<ul class="files">{"".join(yoke_rows)}</ul></div>')
    if not has_library:
        out += ('<p class="aside">Print kits are staged separately (v39+ R120 L8) while R120 L8 replacement plates '
                'await Linux slicing — no superseded pre-R120-L8 thumb plates are bundled here.'
                + (' See <a href="#drawings">Drawings</a> and paper size-check sheets above.' if has_drawings else '')
                + '</p>')

    # Embedded working-hand motion video (rig238).
    if wh_film_path and wh_film_path.is_file():
        poster_path = release.root / wh_film_cfg.get("poster", "") if wh_film_cfg.get("poster") else None
        poster = box = ""
        if poster_path and poster_path.is_file():
            poster = f' poster="{release.href(poster_path)}"'
            head = poster_path.read_bytes()[:24]
            if head[:8] == b"\x89PNG\r\n\x1a\n" and len(head) == 24:
                box = f' width="{int.from_bytes(head[16:20], "big")}" height="{int.from_bytes(head[20:24], "big")}"'
        out += (f'<figure class="film"><video controls muted loop playsinline preload="none"{poster}{box} '
                f'aria-label="{esc(wh_film_cfg.get("label", "Working hand motion"))}">'
                f'<source src="{release.href(wh_film_path)}" type="video/mp4"></video>'
                f'<figcaption><b>{esc(wh_film_cfg.get("label", "Working hand motion"))}</b> '
                f'<span>{esc(wh_film_cfg.get("note", ""))}</span>'
                f'<span class="get">If it does not play here, <a href="{release.href(wh_film_path)}" download>'
                f'download the film</a> ({size(wh_film_path)}, MP4).</span></figcaption></figure>')

    parts_summary = made(release, export["made"])
    out += f'<p class="made"><b>{count_of(export["parts"], "part")}</b> {esc(parts_summary)}</p>'
    if isinstance(proof, dict):
        parents = proof.get("parents") or {}
        bare_s = str(parents.get("bare_manifest_sha256", ""))[:12]
        plate_s = str(parents.get("plate_manifest_sha256", ""))[:12]
        out += (f'<p class="aside">Verified parent manifests: bare 412 <code>{esc(bare_s)}</code> + '
                f'Plate 443 <code>{esc(plate_s)}</code> · export does not inherit bare/Plate motion pins · '
                'physical build is untested.</p>')

    # Separate Revised A2 little-cup trial subsection (never conflated with stock 416 motion pins).
    if a2_export and a2_folder:
        out += f'<div id="working-a2"><h3>{esc(a2_cfg.get("title", "Revised A2 little-cup trial (416 parts)"))}</h3>'
        if a2_cfg.get("note"):
            out += f'<p class="warning">{esc(a2_cfg["note"])}</p>'
        a2_cols = []
        for label, rel_name in (("Full STEP", "assembly.step"), ("Full GLB", "assembly.glb"),
                                ("Cup STEP", "parts/plate_little_dip_cup_relief.step"),
                                ("Cup STL", "parts/plate_little_dip_cup_relief.stl"),
                                ("Finish proof", "finish.json"), ("BOM delta", "bom_delta.csv"),
                                ("Manifest", "manifest.json"), ("416 proof", "proof/motion_416.json"),
                                ("443 proof", "proof/motion_443.json"), ("SHA-256", "SHA256SUMS")):
            f = a2_folder / rel_name
            if f.is_file():
                a2_cols.append((label, f))
        if a2_cols:
            head = "".join(f'<th scope="col">{esc(label)}</th>' for label, _ in a2_cols)
            cells = "".join(
                f'<td data-label="{esc(label)}"><a href="{release.href(f)}" '
                f'aria-label="A2 little relief, {esc(label)}, {esc(size(f))}">{esc(size(f))}</a></td>'
                for label, f in a2_cols
            )
            rel_a2 = a2_folder.relative_to(release.dist).as_posix()
            out += (f'<table class="cad"><thead><tr><th scope="col">A2 trial</th>{head}</tr></thead>'
                    f'<tbody><tr><th scope="row">A2 little relief (416)<small>{esc(rel_a2)}/</small></th>{cells}</tr></tbody></table>')
        out += '</div>'

    # Grip results incl. failed trials (matched mu=0.25 friction238) + offline pickup replay.
    grip_files = release.listed(wh_cfg.get("grip_reports", []))
    replay_html = release.root / "dist/working/pickup_replay.html"
    if grip_files or replay_html.is_file():
        out += '<h3>Grip results &amp; offline replay (simulation only)</h3>'
        if grip_files:
            out += ('<p class="aside">Simulation only — no physical cup or motor tested. '
                    'Read each report for exact friction assumptions, R120 L8 stamps, and failed trials.</p>')
        grip_rows = []
        if replay_html.is_file():
            grip_rows.append(row(release, replay_html, named(release, replay_html),
                                 note="R120 L8 416 recorded pickup replay"))
        grip_rows.extend(row(release, p, named(release, p)) for p in grip_files)
        out += f'<ul class="files">{"".join(grip_rows)}</ul>'

    # Superseding engineering reports (seatproof236, withdraw236).
    eng_files = release.listed(wh_cfg.get("engineering_reports", []))
    if eng_files:
        eng_rows = "".join(row(release, p, named(release, p)) for p in eng_files)
        out += f'<h3>Superseding A2 engineering reports</h3><ul class="files">{eng_rows}</ul>'

    # Show separate measured 416 working-hand audit vs 443 Plate audit when staged (never conflated).
    wh_allow = release.root / "dist/working/motion_allowlist.json"
    pl_allow = release.root / "dist/working/plate_motion_allowlist.json"
    audit_lines = []
    if wh_allow.is_file():
        ad = release.read_json(wh_allow)
        if isinstance(ad, dict):
            h_cnt = len(ad.get("hinges") or {})
            m_cnt = len(ad.get("moves") or {})
            audit_lines.append(
                f'<li><strong>416 Working-hand motion audit (own run, nominal CAD only):</strong> '
                f'{h_cnt} hinges, {m_cnt} moves (<a href="{release.href(wh_allow)}">motion_allowlist.json</a>). '
                'Applies to stock 416 only (refuses A2); nominal 44-move clearance is geometry at exact timing only. '
                'Motion study only. Ring pinch approaches the pad edge. Keep thumb and fingers synchronized when closing a fist.</li>'
            )
    if pl_allow.is_file():
        pd = release.read_json(pl_allow)
        if isinstance(pd, dict):
            h_cnt = len(pd.get("hinges") or {})
            m_cnt = len(pd.get("moves") or {})
            audit_lines.append(
                f'<li><strong>443 Plate motion audit (separate 443-part run, nominal CAD only):</strong> '
                f'{h_cnt} hinges, {m_cnt} moves (<a href="{release.href(pl_allow)}">plate_motion_allowlist.json</a>). '
                'Applies to Plate 443 only; kept strictly separate from 416 Working hand.</li>'
            )
    if audit_lines:
        out += f'<h3>Measured motion audits (separate 416 vs 443)</h3><ul>{"".join(audit_lines)}</ul>'
    cols = []
    for label, key, default in (("STEP", "step", "assembly.step"), ("GLB", "glb", "assembly.glb"),
                                ("FreeCAD", "freecad", "assembly.FCStd"), ("BOM", None, "bom.csv"),
                                ("BOM delta", None, "bom_delta.csv"), ("Manifest", None, "manifest.json"),
                                ("Proof", None, "working_hand.json"), ("SHA-256", None, "SHA256SUMS")):
        file = folder / str(export["manifest"].get(key, default) if key else default)
        if file.is_file():
            cols.append((label, file))
    if cols:
        head = "".join(f'<th scope="col">{esc(label)}</th>' for label, _ in cols)
        cells = "".join(
            f'<td data-label="{esc(label)}"><a href="{release.href(file)}" '
            f'aria-label="Working hand, {esc(label)}, {esc(size(file))}">{esc(size(file))}</a></td>'
            for label, file in cols
        )
        rel_folder = folder.relative_to(release.dist).as_posix()
        out += (f'<h3>Stock 416 working hand files</h3><table class="cad"><thead><tr><th scope="col">Prototype</th>{head}</tr></thead>'
                f'<tbody><tr><th scope="row">Working (416)<small>{esc(rel_folder)}/</small></th>{cells}</tr></tbody></table>')
    already_shown = {
        *(p for p in render_paths), *(p.with_suffix(".json") for p in render_paths),
        *grip_files, *eng_files,
        *(p for p in (working_viewer, wh_film_path, replay_html) if p is not None),
    }
    # Never re-list a refused viewer via the catch-all technical files glob.
    if wh_cfg.get("viewer"):
        already_shown.add(release.root / wh_cfg["viewer"])
    extras = [p for p in release.listed(wh_cfg.get("extras", []))
              if p not in already_shown
              and p.parent.name != "proof_frames"
              and p.name not in {"assembly.step", "assembly.glb", "assembly.FCStd", "bom.csv", "bom_delta.csv",
                                 "manifest.json", "working_hand.json", "SHA256SUMS"}]
    if extras:
        extra_rows = "".join(row(release, p, named(release, p)) for p in extras)
        out += f'<h3>Rig checks, offline replay &amp; technical proofs</h3><ul class="files">{extra_rows}</ul>'
    docs = release.listed(wh_cfg.get("docs", []))
    if docs:
        doc_rows = "".join(row(release, p, named(release, p)) for p in docs)
        out += f'<h3>Working hand notes</h3><ul class="files">{doc_rows}</ul>'
    return out


def appendix_section(release: Release) -> str:
    """Separate portable engineering-study appendix (trial designs only; never mingled with stock)."""
    app_cfg = release.config.get("appendix")
    if not isinstance(app_cfg, dict):
        return ""
    blocks = []
    for study in app_cfg.get("studies", []):
        if not isinstance(study, dict) or not study.get("folder"):
            continue
        folder = release.root / study["folder"]
        if not folder.is_dir():
            continue
        rows = []
        for entry in study.get("files", []):
            if not isinstance(entry, list) or len(entry) < 2:
                continue
            rel, label = entry[0], entry[1]
            note = entry[2] if len(entry) > 2 else ""
            f = folder / rel
            if f.is_file():
                rows.append(row(release, f, label, note=note))
        if not rows:
            continue
        sid = study.get("id", folder.name)
        block = f'<div id="appendix-{esc(sid)}"><h3>{esc(study.get("title", sid))}</h3>'
        if study.get("kind"):
            block += f'<p class="kind">{esc(study["kind"])}</p>'
        if study.get("warning"):
            block += f'<p class="warning">{esc(study["warning"])}</p>'
        block += f'<ul class="files">{"".join(rows)}</ul></div>'
        blocks.append(block)
    return "".join(blocks)


def film(release: Release) -> str:
    """The optional motion film. It never plays by itself, and the file is always one click away."""
    config = release.config.get("film", {})
    path = release.root / config.get("file", "")
    if not config or not path.is_file():
        return ""
    still = release.root / config["poster"]
    box = poster = ""
    if still.is_file():
        poster = f' poster="{release.href(still)}"'
        head = still.read_bytes()[:24]
        if head[:8] == b"\x89PNG\r\n\x1a\n" and len(head) == 24:  # keeps the page still while it loads
            box = f' width="{int.from_bytes(head[16:20], "big")}" height="{int.from_bytes(head[20:24], "big")}"'
    return (f'<figure class="film"><video controls muted loop playsinline preload="none"{poster}{box} '
            f'aria-label="{esc(config["label"])}"><source src="{release.href(path)}" type="video/mp4"></video>'
            f'<figcaption><b>{esc(config["label"])}</b> <span>{esc(config["note"])}</span>'
            f'<span class="get">If it does not play here, <a href="{release.href(path)}" download>download the film</a> '
            f'({size(path)}, MP4) and open it in a video player.</span></figcaption></figure>')


def file_sections(release: Release, checks: list[dict], exports: dict, library: dict | None) -> list[tuple[str, str, str]]:
    sections = []
    for section in release.config["sections"]:
        if section["id"] == "print" and library:
            sections.append(("print", section["title"], print_library(release, library)))
            continue
        body = assemblies(release, exports) if section["id"] == "cad" else ""
        if section["id"] == "checks" and checks:
            body += "<h3>Results</h3><ul class=\"results\">"
            for item in checks:
                link = f' <a href="{release.href(item["file"])}">Report</a>' if item["file"] else ""
                body += (f'<li class="{esc(item["status"])}"><b>{STATES[item["status"]]}</b>'
                         f'<span><strong>{esc(item["title"])}</strong> {esc(item.get("detail", ""))}{link}</span></li>')
            body += "</ul>"
        listed = set()
        for group in section["groups"]:
            files = [p for p in release.listed(group.get("files", [])) if p not in listed]
            listed.update(files)
            rows = "".join(row(release, p, named(release, p), note=drawing_note(p)) for p in files)
            for label, folder, pattern in group.get("folders", []):
                if not (folder.startswith("dist/") or release.config.get("source_links", True)):
                    continue
                count = len(match(release.root / folder, [pattern]))
                if count:
                    rows += row(release, release.root / folder, label, count_of(count, "file"))
            if group.get("parts"):
                rows += part_folders(release, release.config["profile"] or "baseline")
            if rows:
                body += f'<h3>{esc(group["title"])}</h3><ul class="files">{rows}</ul>'
        if body:
            note = f'<p class="aside">{esc(section["note"])}</p>' if section.get("note") else ""
            sections.append((section["id"], section["title"], note + body))
    return sections


def covering(release: Release, look: dict, export: dict | None, images: list[Path],
             viewer: Path | None, notes: dict) -> str:
    words = notes.get("looks", {}).get(look.get("note_key"), {})
    under = look.get("keep_name")  # the mechanism, which every covering shares
    name = look["name"] if under else words.get("name", look["name"])
    out = [f'<article id="{esc(look["variant"])}"{" class=under" if under else ""}>']
    if images:
        out.append(f'<a class="shot" href="{release.href(images[0])}"><img src="{release.href(images[0])}" '
                   f'alt="{esc(name)}, {esc(look["kind"].lower())}, rendered from the CAD"></a>')
    out.append(f'<div><h3>{esc(name)}</h3><p class="kind">{esc(look["kind"])}</p>')
    if words.get("line"):
        out.append(f'<p class="line">{esc(words["line"])}</p>')
    if export:
        parts = made(release, export["made"])
        out.append(f'<p class="made"><b>{count_of(export["parts"], "part")}</b> {esc(parts)}</p>')
        if export["faults"]:
            out.append(f'<p class="state">Export needs work: {esc("; ".join(export["faults"]))}</p>')
    else:
        out.append('<p class="state">No CAD export in this release yet</p>')
    links = []
    if viewer:
        key = look.get("viewer_look", look["variant"])
        links.append(f'<a class="button" href="{release.href(viewer, "#look=" + key)}">Inspect {esc(name)}</a>')
    links += [f'<a href="{release.href(p)}">{esc(view_name(p, look))}</a>' for p in images[1:]]
    if links:
        out.append(f'<nav aria-label="{esc(name)} views">{"".join(links)}</nav>')
    return "".join(out) + "</div></article>"


def page(release: Release, draft: bool) -> str:
    """Gather, then lay out. Gathering fills release.missing."""
    config, root, dist = release.config, release.root, release.dist
    notes = release.notes()
    viewer = release.viewer()
    w_viewer = release.working_viewer()
    images, lead = release.renders()
    exports = {}
    for look in config["looks"]:
        variant = look["variant"]
        exports[variant] = release.export(root / config["variants"] / variant, config["profile"])
        if exports[variant] is None:
            release.need(f"{config['variants']}/{variant}/manifest.json (CAD export)")
        if not images[variant]:
            release.need(f"a render of {variant} in dist/renders/")
    for label, patterns in config["required"].items():
        if not match(root, patterns):
            release.need(f"{label} ({', '.join(patterns)})")
    checks = release.validation()
    library = release.library()
    baseline = [release.export(p.parent, None) for p in walk(root / config["baseline"])
                if p.name == "manifest.json"]
    # The earlier hand is extra. Its gaps do not hold the release back.
    earlier = {f"{e['folder'].relative_to(root).as_posix()} {f}" for e in baseline if e for f in e["faults"]}
    release.missing = [m for m in release.missing if m not in earlier]

    revision = ""
    profile = root / config["profile_file"]
    data = release.read_json(profile) if profile.is_file() else None
    status = (data or {}).get("status", "")
    found = re.search(r"v(\d+(?:\.\d+)*)$", (data or {}).get("schema", ""))
    if found:
        revision = f" s{found[1]}"

    facts = "".join(f"<div><dt>{esc(f[0])}</dt><dd>{esc(f[1])}</dd><dd class=\"why\">{esc(f[2])}</dd></div>"
                    for f in notes.get("facts", []))
    cards = "".join(covering(release, look, exports[look["variant"]], images[look["variant"]], viewer, notes)
                    for look in config["looks"])
    sections = file_sections(release, checks, exports, library)

    not_checked = sorted({item for e in exports.values() if e for item in e["manifest"].get("not_checked", [])})
    limits = "".join(f"<div><h3>{esc(r['title'])}</h3><p>{esc(r['body'])}</p></div>" for r in notes.get("risks", []))
    if not_checked:
        limits += ("<div><h3>Not checked by the CAD export</h3><ul>"
                   + "".join(f"<li>{esc(i[:1].upper() + i[1:])}</li>" for i in not_checked) + "</ul></div>")
    if limits:
        disclaimer = f'<p class="aside">{esc(notes["disclaimer"])}</p>' if notes.get("disclaimer") else ""
        position = next((i for i, s in enumerate(sections) if s[0] == "guides"), len(sections))
        sections.insert(position, ("limits", "Limits", f'{disclaimer}<div class="limits">{limits}</div>'))

    rows = ""
    for export in filter(None, baseline):
        label = export["folder"].name.capitalize()
        if export["step"].is_file():
            rows += row(release, export["step"], f"{label} STEP")
        if (export["folder"] / "stl").is_dir():
            rows += row(release, export["folder"] / "stl", f"{label} STL parts", f"{export['printed']} printed")
    if config["profile"]:
        rows += part_folders(release, "baseline")
    if rows:
        sections.append(("baseline", "Baseline",
                         '<p class="aside">The earlier, wider hand, kept for reference. '
                         f'Do not mix its parts with Slim.</p><ul class="files">{rows}</ul>'))

    if moving := film(release):
        sections.insert(0, ("motion", config["film"]["title"], moving))

    has_drawings = any(i == "drawings" for i, _, _ in sections)
    wh_html = working_hand_section(release, working_viewer=w_viewer, has_library=bool(library),
                                   has_drawings=has_drawings)
    working_first = bool(wh_html and w_viewer)
    working_block = ""
    if wh_html:
        wh_cfg = config["working_hand"]
        if working_first:
            working_block = f'<section id="working"><h2>{esc(wh_cfg["title"])}</h2><div>{wh_html}</div></section>'
        else:
            insert_at = 1 if sections and sections[0][0] == "motion" else 0
            sections.insert(insert_at, ("working", wh_cfg["title"], wh_html))

    # Separate portable engineering-study appendix (trial designs only, never mingled with stock).
    app_html = appendix_section(release)
    if app_html:
        app_cfg = config.get("appendix", {})
        sections.append((app_cfg.get("id", "appendix"), app_cfg.get("title", "Engineering study appendix"), app_html))

    # Last, on its own ground: a different hand, not another Slim section.
    other = contour(release)
    if other:
        sections.append(("contour", config["contour"]["title"], other))

    names = {"contour": config["contour"].get("menu"),
             "working": config.get("working_hand", {}).get("menu"),
             "appendix": config.get("appendix", {}).get("menu")}
    if working_first:
        menu = [("working", names["working"] or "Working hand"), ("coverings", "Optional styling & shells")] + [
            (i, names.get(i) or t) for i, t, _ in sections]
    else:
        menu = [("coverings", "Coverings")] + [(i, names.get(i) or t) for i, t, _ in sections]
    menu = "".join(f'<a href="#{i}">{esc(t)}</a>' for i, t in menu)
    banner = ""
    if draft:
        items = "".join(f"<li>{esc(m)}</li>" for m in release.missing) or "<li>Built with --draft</li>"
        banner = (f'<details class="draft"><summary>Draft, not a release. {count_of(len(release.missing), "item")} '
                  f'outstanding</summary><ul>{items}</ul></details>')
    # The three things people come for, on the first screen.
    kits = release.root / config["print_library"]
    actions = []
    if working_first:
        actions.append((release.href(w_viewer), "Open 416 motion viewer"))
        if "pinch_index" in release.working_poses:
            actions.append((release.href(w_viewer, "#pose=pinch_index&view=wires"), "Pinch index (wires)"))
        elif "round_ok" in release.working_poses:
            actions.append((release.href(w_viewer, "#pose=round_ok&view=wires"), "Round OK (wires)"))
        w_step = release.root / config["working_hand"]["folder"] / "assembly.step"
        if w_step.is_file():
            actions.append((release.href(w_step), "Working STEP"))
        if (release.root / config["working_hand"].get("a2_relief", {}).get("folder", "") / "assembly.step").is_file():
            actions.append(("#working-a2", "Revised A2 trial"))
        if library:
            actions.append((release.href(kits / "index.html"), "Print kits"))
        elif has_drawings:
            actions.append(("#drawings", "Drawings"))
    else:
        if wh_html:
            actions.append(("#working", "Working hand (416)"))
            replay_btn = release.root / "dist/working/pickup_replay.html"
            if replay_btn.is_file():
                actions.append((release.href(replay_btn), "Pickup replay (416)"))
        if viewer:
            actions.append((release.href(viewer), "Inspect in 3D"))
        if any(i == "cad" for i, _, _ in sections):
            actions.append(("#cad", "Get the CAD"))
        if library:
            actions.append((release.href(kits / "index.html"), "Print a prototype"))
        elif any(i == "print" for i, _, _ in sections):
            actions.append(("#print", "Print files"))
    actions = "".join(f'<a class="button" href="{link}">{esc(words)}</a>' for link, words in actions)
    sheets = release.listed(["docs/size-check/*.pdf"]) or release.listed([f"{config['print_library']}/size-check/*.pdf"])
    quick = "".join(f'<a href="{release.href(p)}">{"US Letter" if "Letter" in p.stem else "A4"}</a>' for p in sheets)
    # What someone can try today: the hand on paper, first print, intake, and engineering appendix.
    quick = [f"<span>Full size on paper {quick}</span>"] if quick else []
    first_p = kits / "0-fingertip-sample/index.html"
    unpowered = kits / "2-passive-hand/index.html"
    if library and (first_p.is_file() or unpowered.is_file()):
        p_links = []
        if first_p.is_file():
            p_links.append(f'<a href="{release.href(first_p)}">Fingertip sample</a>')
        if unpowered.is_file():
            p_links.append(f'<a href="{release.href(unpowered)}">Unpowered hand</a>')
        quick.append(f'<span>To print without motors {" ".join(p_links)}</span>')
    intake_a4 = release.root / "dist/intake/hand20-j1506-intake-A4.pdf"
    intake_en = release.root / "dist/intake/j1506_leaded_sample_request_en.txt"
    if intake_a4.is_file() or intake_en.is_file():
        i_links = []
        if intake_a4.is_file():
            i_links.append(f'<a href="{release.href(intake_a4)}">Intake A4</a>')
        if intake_en.is_file():
            i_links.append(f'<a href="{release.href(intake_en)}">Request EN</a>')
        quick.append(f'<span>Supplier intake {" ".join(i_links)}</span>')
    app_pdf = release.root / "dist/appendix/astra-fit245/views/inspection.pdf"
    if app_html and app_pdf.is_file():
        quick.append(f'<span>Trial study <a href="#appendix">J10 &amp; finger-fit appendix</a> '
                     f'(<a href="{release.href(app_pdf)}">5-sheet PDF</a>)</span>')
    quick = f'<p class="quick">{"".join(quick)}</p>' if quick else ""
    hero = ""
    if lead:
        hero += (f'<a class="lead" href="{release.href(lead[0])}"><img src="{release.href(lead[0])}" '
                 'alt="HAND20 coverings, rendered from the CAD"></a>')
    more = "".join(f'<a href="{release.href(p)}">{esc(title(p))}</a>' for p in lead[1:])
    if more:
        hero += f'<nav class="more" aria-label="More renders">{more}</nav>'
    body = "".join(f'<section id="{i}"><h2>{esc(t)}</h2><div>{content}</div></section>' for i, t, content in sections)

    coverings_block = (
        '<section id="coverings"><h2>Optional styling &amp; shells</h2><div>'
        '<p class="aside">Optional R120 L8 cover and shell looks sharing the same 20-axis lifted-thumb mechanism — '
        'kept in their own section, separate from the 416 working hand. '
        'Superseded pre-R120-L8 thumb mounts and historical comparisons are excluded.</p>'
        f'<div class="coverings">{cards}</div></div></section>'
    ) if working_first else f'<div id="coverings" class="coverings">{cards}</div>'

    kind_line = f"{(config['profile'] or 'baseline').capitalize()}{revision}"
    return document(config["name"] + (" (draft)" if draft else ""), f"""{banner}<header>
<h1>{esc(config["name"])}</h1>
<div>
<p class="sub">A right hand with twenty joints and a drive at each one.</p>
<p class="status">{esc(kind_line)}. {esc(status)}</p>
</div>
{f'<div class="actions" data-primary>{actions}</div>' if actions else ''}
{quick}
</header>
<main>
{f'<div class="hero">{hero}</div>' if hero else ''}
<nav class="menu" aria-label="Sections">{menu}</nav>
{f'<dl class="facts">{facts}</dl>' if facts else ''}
{working_block}
{coverings_block}
{body}
</main>
<footer>
<p>Everything here opens from this folder, without a network. Open STEP and 3MF files from Finder.</p>
<p><a href="{INVENTORY}">File inventory</a> <a href="{SUMS}">SHA-256 sums</a></p>
</footer>
""")


def write(path: Path, text: str):
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_bytes(text.encode("utf-8"))
    os.replace(temporary, path)


def size_check_errors(root: Path, config: dict) -> list[str]:
    """Verify packaged print-library size-check PDFs match canonical docs/size-check/*.pdf."""
    canonical = {p.name: p for p in match(root, ["docs/size-check/*.pdf"])}
    packaged = {p.name: p for p in match(root, [f"{config['print_library']}/size-check/*.pdf"])}
    if not canonical or not packaged:
        return []
    errors = []
    for name, src in sorted(canonical.items()):
        copy = packaged.get(name)
        if not copy:
            errors.append(f"{config['print_library']}/size-check/{name} is missing (canonical docs/size-check/{name} exists)")
        elif sha256(copy) != sha256(src):
            errors.append(f"{config['print_library']}/size-check/{name} is stale (differs from docs/size-check/{name}); rebuild print library")
    for name in sorted(set(packaged) - set(canonical)):
        errors.append(f"{config['print_library']}/size-check/{name} has no canonical match in docs/size-check/")
    return errors


def build(root: Path, config: dict, draft=False):
    """Returns (ok, missing, errors, notes). A failed release leaves no index behind."""
    root = root.resolve()
    release = Release(root, config)
    index = release.dist / INDEX
    if index.is_file() and MARKER not in index.read_text(encoding="utf-8", errors="replace"):
        return False, [], [f"dist/{INDEX} was not written by this tool, move it away first"], []
    release.dist.mkdir(parents=True, exist_ok=True)
    # The page links to the two lists written after it.
    outputs = [index, release.dist / INVENTORY, release.dist / SUMS]
    for path in outputs[1:]:
        path.touch()
    text = page(release, draft)
    if release.missing and not draft:
        for path in outputs:
            path.unlink(missing_ok=True)
        return False, release.missing, [], []
    write(index, text)
    linked = check.check_links(root, release.dist, config.get("source_links", True))[1]
    write(release.dist / INVENTORY, check.inventory_text(check.inventory(root, release.dist, linked, config)))
    write(release.dist / SUMS, check.sums_text(release.dist))
    errors, notes = check.check(root, config)
    for err in size_check_errors(root, config):
        if err not in errors:
            errors.append(err)
    if errors and not draft:
        for path in outputs:
            path.unlink(missing_ok=True)
    return not errors, release.missing, errors, notes


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--root", type=Path, default=HERE.parent, help="folder holding dist/")
    parser.add_argument("--config", type=Path)
    parser.add_argument("--draft", action="store_true", help="accept gaps and mark the page as a draft")
    args = parser.parse_args(argv)
    ok, missing, errors, notes = build(args.root, load_config(args.config), args.draft)
    for item in missing:
        print("draft " if args.draft else "MISSING ", item)
    for note in notes:
        print("note ", note)
    for error in errors:
        print("FAIL ", error)
    if ok:
        print(("DRAFT " if args.draft else "") + f"written: dist/{INDEX}, {INVENTORY}, {SUMS}")
        return 0
    print("not released" if not args.draft else "draft has integrity failures, do not share it")
    return 1


if __name__ == "__main__":
    sys.exit(main())
