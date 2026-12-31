"""Renew the Pearl wrist opening after its wrist moved: python -m qualification.cuff_release.renew (one solve, a minute or two)."""
import hashlib, json
from handcad import organic as shape
from slim import organic
from . import check as K, collar as C

SOURCES = K.COVER_SOURCES['pearl']


def main():
    f = C.HERE / 'data' / 'pearl_opening.json'; d = json.loads(f.read_text()); root = C.HERE.parents[1]
    d['levels'] = {y: [[round(v.X, 4), round(v.Z, 4)] for v in shape._opening(organic.hand(), 'neutral', 0., float(y)).Vertices()] for y in d['levels']}
    d['sources'] = {s: hashlib.sha256((root / s).read_bytes()).hexdigest() for s in SOURCES}; f.write_text(json.dumps(d, indent=0) + '\n'); print(f)


if __name__ == '__main__': main()
