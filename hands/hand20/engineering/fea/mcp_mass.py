"""Mass and gravity ledger for the four MCP links (now 17-4PH H900 in analysis24) vs 7075-T6.

python -m engineering.fea.mcp_mass --out OUT
"""
import argparse
import hashlib
import json
from pathlib import Path

from slim import links, profile as P
from engineering.fea import loads as L
from engineering.fea.study import MATERIALS

G = 9.80665
rho = {k: v['density_g_cm3']*1e-3 for k, v in MATERIALS['materials'].items()}       # g/mm3


def table():
    out, diff = {}, rho['17-4PH H900'] - rho['7075-T651']
    for digit in P.FINGERS:
        body = links._metal(f'{digit}_mcp', f'{digit}_pip')
        cad_mat = links.phalanx(f'{digit}_mcp', f'{digit}_pip')[0].material
        v, y = body.Volume(), body.Center().y
        out[digit] = {'cad_material': cad_mat, 'volume_mm3': round(v, 2),
                      'mass_7075_g': round(v*rho['7075-T651'], 2),
                      'mass_H900_g': round(v*rho['17-4PH H900'], 2), 'added_g': round(v*diff, 2),
                      'added_mcp_gravity_Nmm': round(v*diff*G*y/1000, 2),
                      'added_spread_gravity_Nmm': round(v*diff*G*(y + P.CONFIG['spread_offset'])/1000, 2)}
    out['added_total_g'] = round(sum(out[d]['added_g'] for d in P.FINGERS), 1)
    out['total_H900_mcp_g'] = round(sum(out[d]['mass_H900_g'] for d in P.FINGERS), 1)
    out['links_py_sha256'] = hashlib.sha256(Path(links.__file__).read_bytes()).hexdigest()
    # Real distal middle-finger gravity (drives + metal + printed cheeks/tips) in neutral & reach.
    fg_sp, mg_sp, m_sp = L.gravity_wrench('middle_spread', 'neutral', L.adverse_down('middle_spread', 'press', 'neutral'))
    fg_mc, mg_mc, m_mc = L.gravity_wrench('middle_mcp', 'neutral', L.adverse_down('middle_mcp', 'side', 'neutral'))
    out['middle_distal_neutral'] = {
        'spread_distal_mass_g': round(m_sp, 1),
        'spread_adverse_gravity_Nmm': round(float(abs(mg_sp[2])), 2),
        'mcp_distal_mass_g': round(m_mc, 1),
        'mcp_adverse_gravity_Nmm': round(float(abs(mg_mc[2])), 2),
    }
    return out


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--out', type=Path, default=Path('.'))
    a = cli.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    res = table()
    (a.out/'mcp_mass.json').write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
