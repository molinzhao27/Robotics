"""The few page pieces build.py and library.py share."""
from __future__ import annotations

import base64
import html
import posixpath
import re
from urllib.parse import quote, unquote

from common import HERE, MARKER


def esc(value) -> str:
    return html.escape(str(value), quote=True)


def count_of(number: int, word: str) -> str:
    return f"{number} {word}{'' if number == 1 else 's'}"


def document(title: str, body: str) -> str:
    """One page that needs nothing else: the 3D viewers' typeface travels inside it."""
    font = base64.b64encode((HERE.parent / "viewer/vendor/instrument-sans.woff2").read_bytes()).decode()
    style = (HERE / "style.css").read_text(encoding="utf-8").replace("FONT_DATA", font)
    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; img-src 'self' file: data:; media-src 'self' file:; font-src data:; style-src 'unsafe-inline'">
{MARKER}
<title>{esc(title)}</title>
<style>
{style}</style>
</head>
<body>
{body}</body>
</html>
"""


# ---- Guides: the small part of Markdown the project's notes use

def markdown(text: str, link) -> str:
    """`link(target)` gives the address to use from the new page, or None to keep
    only the words: a guide must not point at something that was left behind."""

    def inline(value: str) -> str:
        codes = []

        def stash(found):
            codes.append(f"<code>{esc(found[1])}</code>")
            return f"\x00{len(codes) - 1}\x00"

        value = re.sub(r"`([^`]*)`", stash, value)
        value = esc(value)

        def anchor(found):
            bang, words, target = found[1], found[2], html.unescape(found[3])
            new = link(unquote(target))
            if new is None:
                return words
            if bang:
                return f'<img src="{esc(new)}" alt="{words}">'
            return f'<a href="{esc(new)}">{words}</a>'

        value = re.sub(r"(!?)\[((?:[^\[\]]|\[[^\]]*\])*)\]\(([^)\s]+)\)", anchor, value)
        value = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", value)
        return re.sub(r"\x00(\d+)\x00", lambda m: codes[int(m[1])], value)

    def cells(line: str) -> list[str]:
        return [c.strip() for c in line.strip().strip("|").split("|")]

    out, lines, i = [], text.splitlines(), 0
    while i < len(lines):
        line = lines[i]
        if line.startswith("```"):
            block = []
            i += 1
            while i < len(lines) and not lines[i].startswith("```"):
                block.append(lines[i])
                i += 1
            out.append(f"<pre>{esc(chr(10).join(block))}</pre>")
        elif found := re.match(r"(#{1,4})\s+(.*)", line):
            level = len(found[1])
            out.append(f"<h{level}>{inline(found[2])}</h{level}>")
        elif line.startswith("|") and i + 1 < len(lines) and re.match(r"\|[\s:|-]+\|?$", lines[i + 1]):
            head = "".join(f"<th>{inline(c)}</th>" for c in cells(line))
            i += 2
            rows = ""
            while i < len(lines) and lines[i].startswith("|"):
                rows += "<tr>" + "".join(f"<td>{inline(c)}</td>" for c in cells(lines[i])) + "</tr>"
                i += 1
            out.append(f'<div class="scroll"><table><thead><tr>{head}</tr></thead><tbody>{rows}</tbody></table></div>')
            continue
        elif found := re.match(r"\s*(\*|-|\d+\.)\s+(.*)", line):
            tag = "ol" if found[1][0].isdigit() else "ul"
            start = f' start="{found[1][:-1]}"' if tag == "ol" else ""
            items = []
            while i < len(lines):
                item = re.match(r"\s*(\*|-|\d+\.)\s+(.*)", lines[i])
                if item:
                    items.append(item[2])
                elif lines[i].startswith("  ") and lines[i].strip() and items:
                    items[-1] += " " + lines[i].strip()
                else:
                    break
                i += 1
            out.append(f"<{tag}{start}>" + "".join(f"<li>{inline(x)}</li>" for x in items) + f"</{tag}>")
            continue
        elif line.strip():
            paragraph = [line.lstrip("> ")]
            while i + 1 < len(lines) and lines[i + 1].strip() and not re.match(r"(#|\||```|\s*(\*|-|\d+\.)\s)", lines[i + 1]):
                i += 1
                paragraph.append(lines[i].lstrip("> "))
            out.append(f"<p>{inline(' '.join(paragraph))}</p>")
        i += 1
    return "\n".join(out)


def relative(target: str, page: str) -> str:
    """Address of one library file from another, both given from the library root."""
    return quote(posixpath.relpath(target, posixpath.dirname(page) or "."))
