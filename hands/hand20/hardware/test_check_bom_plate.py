#!/usr/bin/env python3
"""The Plate hand needs four longer guard screws, and only the Plate hand."""
import tempfile
import unittest
from pathlib import Path

from check_bom import check
from test_check_bom import _full_slim_rows, _write_bom

SHIELD = {"name": "plate_shield", "quantity": 1, "sku": "", "process": "print",
          "material": "PETG, matte white", "group": "mechanical", "link": "palm", "stl": ""}


class PlateGuardScrews(unittest.TestCase):
    def run_bom(self, length, shield, last=None):
        rows = _full_slim_rows()
        guard = [r for r in rows if r["name"].startswith("palm_guard_") and r["name"].endswith("_screw")]
        self.assertEqual(len(guard), 4)
        for row in guard:
            row["sku"] = f"ISO 14581 M2x{length}"
        if last:
            guard[-1]["sku"] = f"ISO 14581 M2x{last}"
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bom.csv"
            _write_bom(path, rows + ([SHIELD] if shield else []))
            return check("slim", path)

    def test_right_pairs_pass(self):
        lines, problems = self.run_bom(8, True)
        self.assertEqual(problems, [])
        self.assertTrue(any("S8p" in line and "M2x8" in line for line in lines))
        lines, problems = self.run_bom(6, False)
        self.assertEqual(problems, [])
        self.assertFalse(any("S8p" in line for line in lines))

    def test_wrong_pairs_fail(self):
        for args, count in (((6, True), 4), ((8, False), 4), ((8, True, 6), 1)):
            _, problems = self.run_bom(*args)
            self.assertEqual(sum("SKU differs: palm_guard_" in p for p in problems), count, args)


if __name__ == "__main__":
    unittest.main()
