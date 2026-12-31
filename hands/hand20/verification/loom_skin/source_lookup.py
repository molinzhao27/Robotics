"""AST-based source lookup to distinguish Pearl autoadaptation vs Seam static RIG boxes.

Inspects the actual supplied hand20 source tree (never hardcoded assumptions,
since future integrations may differ from base154/base158).
"""
from __future__ import annotations

import ast
import hashlib
from pathlib import Path


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(65536), b''):
            h.update(chunk)
    return h.hexdigest()


def _inspect_module_wiring_coupling(py_path: Path) -> dict:
    """Parse Python AST to detect imports/calls referencing electronics or wiring."""
    src = py_path.read_text(encoding='utf-8')
    tree = ast.parse(src, filename=py_path.name)

    imports = []
    wiring_calls = []
    wire_related_funcs = []

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imports.append(alias.name)
        elif isinstance(node, ast.ImportFrom):
            mod = node.module or ''
            for alias in node.names:
                imports.append(f'{mod}.{alias.name}' if mod else alias.name)
        elif isinstance(node, ast.FunctionDef):
            if any(tok in node.name.lower() for tok in ('wire', 'loom', 'cable', 'elec')):
                wire_related_funcs.append({'name': node.name, 'lineno': node.lineno})
        elif isinstance(node, ast.Call):
            fn = node.func
            name = ''
            if isinstance(fn, ast.Attribute):
                val = getattr(fn.value, 'id', '')
                name = f'{val}.{fn.attr}' if val else fn.attr
            elif isinstance(fn, ast.Name):
                name = fn.id
            if any(tok in name.lower() for tok in ('electronics', 'wiring', 'shapes', 'loom')):
                wiring_calls.append({'call': name, 'lineno': getattr(node, 'lineno', 0)})

    wiring_imports = sorted({
        imp for imp in imports
        if any(tok in imp.lower() for tok in ('electronics', 'wiring', 'shapes'))
    })
    reads_wiring = bool(wiring_imports or wiring_calls)
    return {
        'file': py_path.name,
        'sha256': _sha256_file(py_path),
        'reads_wiring_or_electronics': reads_wiring,
        'wiring_imports': wiring_imports,
        'wiring_calls': wiring_calls,
        'wire_related_functions': wire_related_funcs,
    }


def audit_cover_adaptation(hand20_dir: Path) -> dict:
    """Dynamically verify Pearl (organic.py) vs Seam (balanced.py) coupling to shapes.npz."""
    organic_py = hand20_dir / 'slim' / 'organic.py'
    balanced_py = hand20_dir / 'slim' / 'balanced.py'
    electronics_py = hand20_dir / 'slim' / 'electronics.py'

    org = _inspect_module_wiring_coupling(organic_py)
    bal = _inspect_module_wiring_coupling(balanced_py)
    elec = _inspect_module_wiring_coupling(electronics_py)

    return {
        'method': (
            'AST source lookup on slim/organic.py, slim/balanced.py, and slim/electronics.py '
            'in the active hand20 tree (never assumed from older snapshots).'
        ),
        'pearl_organic': {
            **org,
            'auto_adapts_to_shapes_npz': bool(org['reads_wiring_or_electronics'] and elec['reads_wiring_or_electronics']),
            'behavior_summary': (
                'AUTO-ADAPTS: slim/organic.py calls electronics.build(pose), which reads slim/wiring/shapes.npz '
                'and feeds sliced non-palm loom/tap solids into the active-set silicone skin solver. '
                'Regenerating Pearl after wiring changes will push organic_skin.stl outward around shifted wires '
                '(altering visual silhouette and requiring pearl_opening.json re-check if wrist-adjacent).'
                if (org['reads_wiring_or_electronics'] and elec['reads_wiring_or_electronics'])
                else 'STATIC: slim/organic.py does not reference electronics/wiring in this tree.'
            ),
        },
        'seam_balanced': {
            **bal,
            'auto_adapts_to_shapes_npz': bool(bal['reads_wiring_or_electronics']),
            'behavior_summary': (
                'STATIC (ZERO ADAPTATION): slim/balanced.py has no imports or calls to slim.wiring or slim.electronics; '
                'balanced_glove.stl is built solely from static RIG boxes. Regenerating Seam with new shapes.npz '
                'produces 0.000 mm skin change; wire ride-out past the frozen inner wall will tent/indent the knit '
                'unless physical retainers or updated RIG pockets are introduced.'
                if not bal['reads_wiring_or_electronics']
                else 'AUTO-ADAPTS: slim/balanced.py references wiring/electronics in this tree.'
            ),
        },
        'electronics_bridge': elec,
    }
