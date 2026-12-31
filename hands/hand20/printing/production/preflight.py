"""Reject 3MF projects that crash Anycubic Slicer Next 2.0.0.3 from its command line. Reads only.

A non-empty plate name makes the CLI build a GUI label without a window and segfault in
PartPlate::generate_plate_name_texture(). Put labels in file names and object names instead.
"""

import argparse
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import BadZipFile, ZipFile

SETTINGS = "Metadata/model_settings.config"


def plate_names(project):
    """Return every non-empty plate name. Whitespace counts, since the slicer only skips empty text."""
    found = []
    with ZipFile(project) as archive:
        for member in archive.infolist():
            if member.filename != SETTINGS:
                continue
            config = ET.fromstring(archive.read(member))
            for item in config.iter("metadata"):
                if item.get("key") == "plater_name":
                    text = item.get("value") or item.text or ""
                    if text:
                        found.append(text)
    return found


def require(project):
    try:
        names = plate_names(project)
    except (BadZipFile, ET.ParseError, OSError) as error:
        raise ValueError(f"cannot check plate names in {Path(project).name}: {error}") from error
    if names:
        raise ValueError(f"plate name {names} would crash the slicer, label the file instead")


def scan(paths):
    files = []
    for path in paths:
        files += sorted(path.rglob("*.3mf")) if path.is_dir() else [path]
    bad = 0
    for file in files:
        try:
            names = plate_names(file)
            text = f"REJECT plate names {names}" if names else "ok"
        except (BadZipFile, ET.ParseError, OSError) as error:
            names, text = [str(error)], f"REJECT unreadable: {error}"
        bad += bool(names)
        print(text, file)
    print(f"{len(files)} projects, {bad} rejected")
    return int(bool(bad) or not files)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="3MF files or folders")
    raise SystemExit(scan(parser.parse_args().paths))
