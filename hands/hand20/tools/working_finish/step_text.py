"""Swap one part inside a STEP assembly as text. Every other line of the file stays as it is.

Reading and rewriting 416 parts through a CAD kernel would touch all of them. Here only the block of one
part is replaced, so the rest can be compared byte for byte. Works on files written by handcad.export_step.
"""
from __future__ import annotations

import re

_START = re.compile(rb"^#(\d+) = ")
_REF = re.compile(rb"#(\d+)")
_TEXT = re.compile(rb"'(?:[^']|'')*'")


class StepError(ValueError):
    """The file is not laid out as expected, so nothing is replaced."""


def entities(raw: bytes) -> tuple[bytes, dict[int, bytes], bytes]:
    """Header, entity number -> its exact lines, and footer. Joined again they are the file."""
    begin, end = raw.index(b"DATA;\n") + 6, raw.rindex(b"ENDSEC;\n")
    out, number, held = {}, None, []
    for line in raw[begin:end].splitlines(keepends=True):
        found = _START.match(line)
        if found:
            if number is not None:
                out[number] = b"".join(held)
            number, held = int(found[1]), []
            if number in out:
                raise StepError(f"entity #{number} is defined twice")
        elif number is None:
            raise StepError("text before the first entity")
        held.append(line)
    if number is not None:
        out[number] = b"".join(held)
    return raw[:begin], out, raw[end:]


def refs(text: bytes) -> list[int]:
    """Entity numbers this entity points at. Its own number and quoted text do not count."""
    return [int(n) for n in _REF.findall(_TEXT.sub(b"''", text.split(b" = ", 1)[1]))]


def _one(ents, kind: bytes, test=lambda t: True) -> int:
    found = [n for n, t in ents.items() if t.split(b" = ", 1)[1].startswith(kind) and test(t)]
    if len(found) != 1:
        raise StepError(f"expected one {kind.decode()}, found {len(found)}")
    return found[0]


def _closure(ents, root: int, stop=()) -> set[int]:
    seen, todo = set(), [root]
    while todo:
        n = todo.pop()
        if n not in seen and n not in stop:
            seen.add(n)
            todo += refs(ents[n])
    return seen


def part(ents, name: str) -> dict:
    """Entity numbers of one part: product, solid, its geometry and its unit context."""
    quoted = f"'{name}'".encode()
    product = _one(ents, b"PRODUCT(", lambda t: quoted in t)
    formation = _one(ents, b"PRODUCT_DEFINITION_FORMATION(", lambda t: product in refs(t))
    design = _one(ents, b"PRODUCT_DEFINITION(", lambda t: formation in refs(t))
    usage = _one(ents, b"NEXT_ASSEMBLY_USAGE_OCCURRENCE(", lambda t: design in refs(t))
    shape = _one(ents, b"PRODUCT_DEFINITION_SHAPE(", lambda t: design in refs(t))
    link = _one(ents, b"SHAPE_DEFINITION_REPRESENTATION(", lambda t: shape in refs(t))
    rep = next(n for n in refs(ents[link]) if n != shape)
    *items, context = refs(ents[rep])
    solids = [n for n in items if b"MANIFOLD_SOLID_BREP(" in ents[n]]
    if len(solids) != 1:
        raise StepError(f"{name}: expected one solid, found {len(solids)}")
    return dict(product=product, usage=usage, rep=rep, solid=solids[0], context=context,
                geometry=_closure(ents, solids[0]))


def single(raw: bytes, name: str) -> bytes:
    """A small STEP file that holds this one part, in assembly coordinates."""
    head, ents, foot = entities(raw)
    p = part(ents, name)
    keep = _closure(ents, next(n for n, t in ents.items() if b" = SHAPE_DEFINITION_REPRESENTATION(" in t
                               and p["rep"] in refs(t)))
    return head + b"".join(ents[n] for n in sorted(keep)) + foot


def _renumber(text: bytes, table: dict[int, int]) -> bytes:
    def swap(piece):
        return _REF.sub(lambda m: b"#%d" % table[int(m[1])], piece)
    out, at = [], 0
    for quoted in _TEXT.finditer(text):
        out += [swap(text[at:quoted.start()]), quoted[0]]
        at = quoted.end()
    return b"".join([*out, swap(text[at:])])


def replace(raw: bytes, name: str, new_name: str, donor: bytes, donor_name: str, title: tuple[str, str]) -> bytes:
    """Put the solid of `donor` in the place of `name`. `title` is the old and new name of the assembly.

    Only these change: the lines of the old solid, the two lines that name the part, and the assembly name.
    The solid keeps its entity number, so its colour, units and placement stay untouched.
    """
    head, ents, foot = entities(raw)
    _, other, _ = entities(donor)
    old, new = part(ents, name), part(other, donor_name)
    gone = old["geometry"] - {old["solid"]}
    users = [n for n, t in ents.items() if n not in old["geometry"] and gone & set(refs(t))]
    if users:
        raise StepError(f"{name}: its geometry is also used by #{users[0]}")
    top = max(ents)
    table = {n: top + 1 + i for i, n in enumerate(sorted(new["geometry"] - {new["solid"]}))}
    table[new["solid"]] = old["solid"]
    fresh = [_renumber(other[n], table) for n in sorted(new["geometry"])]
    root = _one(ents, b"PRODUCT(", lambda t: f"'{title[0]}'".encode() in t)
    renamed = {root: title, old["product"]: (name, new_name), old["usage"]: (name, new_name)}
    out = [head]
    for n, text in ents.items():
        if n == old["solid"]:
            out += fresh
        elif n in renamed:
            a, b = (f"'{x}'".encode() for x in renamed[n])
            out.append(text.replace(a, b))
        elif n not in gone:
            out.append(text)
    return b"".join([*out, foot])


def untouched(stock: bytes, result: bytes, name: str, new_name: str, title: tuple[str, str]) -> dict:
    """Prove from the two files alone that nothing outside the one part changed."""
    (ha, a, fa), (hb, b, fb) = entities(stock), entities(result)
    old, new = part(a, name), part(b, new_name)
    if (ha, fa) != (hb, fb):
        raise StepError("the header or footer changed")
    if [old[k] for k in ("product", "usage", "rep", "solid", "context")] != \
            [new[k] for k in ("product", "usage", "rep", "solid", "context")]:
        raise StepError("the part moved to other entities")
    names = {old["product"]: (name, new_name), old["usage"]: (name, new_name),
             _one(a, b"PRODUCT(", lambda t: f"'{title[0]}'".encode() in t): title}
    rest_a, rest_b = set(a) - old["geometry"], set(b) - new["geometry"]
    if rest_a != rest_b:
        raise StepError(f"{len(rest_a ^ rest_b)} entities outside the part were added or lost")
    for n in rest_a:
        want = a[n]
        if n in names:
            want = want.replace(*(f"'{x}'".encode() for x in names[n]))
        if want != b[n]:
            raise StepError(f"entity #{n} outside the part changed")
    order = [n for n in b if n in rest_b]
    if order != [n for n in a if n in rest_a]:
        raise StepError("entities outside the part changed order")
    return {"entities_identical": len(rest_a) - len(names), "entities_renamed": len(names),
            "entities_removed": len(old["geometry"]), "entities_added": len(new["geometry"])}
