"""Cut sheets drawn in millimetres. Hands are 1:1 on A3, fingertips 3:1."""
from __future__ import annotations

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402

from .hand import DIGITS, FINGERS  # noqa: E402
from .measure import WINDOW, approved, pad_targets  # noqa: E402

W, H = 420., 297.
INK, SOFT, HAIR, GRID, PERSON = '#191919', '#666666', '#b9b9b6', '#e9e9e6', '#257de0'
SERIES = ('#257de0', '#f47230', '#00b894', '#f2a600')           # fixed order, one per covered hand
FRONT, SIDE = (-126., 68., -32., 206.), (-46., 34., -32., 206.)
plt.rcParams.update({'font.family': ['Helvetica Neue', 'Arial', 'DejaVu Sans'], 'svg.fonttype': 'path', 'pdf.fonttype': 42,
                     'axes.unicode_minus': False, 'svg.hashsalt': 'hand20'})


class Page:
    """One figure whose data units are page millimetres, so 1 mm in a drawing is 1 mm on paper."""

    def __init__(self, title, note, w=W, h=H):
        self.fig = plt.figure(figsize=(w / 25.4, h / 25.4), facecolor='white')
        self.ax = self.fig.add_axes((0, 0, 1, 1))
        self.ax.set(xlim=(0, w), ylim=(0, h))
        self.ax.axis('off')
        self.w, self.h = w, h
        self.text(14, h - 16, title, 17, weight='bold')
        self.text(14, h - 23.5, note, 9, SOFT)

    def text(self, x, y, s, size=8., color=INK, ha='left', va='baseline', **kw):
        return self.ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va, **kw)

    def line(self, x, y, color=INK, lw=.6, **kw):
        self.ax.plot(x, y, color=color, lw=lw, **{'solid_capstyle': 'butt', **kw})

    def ruler(self, x, y, lo, hi, scale=1., vertical=False, label=10):
        """1 mm ticks, longer each 5 and 10. x, y is where value 0 sits."""
        v = np.arange(np.ceil(lo), np.floor(hi) + .5)
        size = np.where(v % 10 == 0, 2.6, np.where(v % 5 == 0, 1.8, 1.))
        if vertical:
            seg = [((x, y + a * scale), (x - b, y + a * scale)) for a, b in zip(v, size)]
        else:
            seg = [((x + a * scale, y), (x + a * scale, y - b)) for a, b in zip(v, size)]
        self.ax.add_collection(LineCollection(seg, colors=SOFT, linewidths=.35))
        for a in v[v % label == 0]:
            if vertical:
                self.text(x - 3.4, y + a * scale, f'{a:.0f}', 6, SOFT, 'right', 'center')
            else:
                self.text(x + a * scale, y - 3.2, f'{a:.0f}', 6, SOFT, 'center', 'top')

    def bar(self, x, y):
        self.line([x, x + 100], [y, y], lw=.8)
        for k in (0, 50, 100):
            self.line([x + k] * 2, [y - 1.5, y + 1.5], lw=.8)
        self.text(x, y + 2.8, 'Print check: this line is 100 mm at 100 % scale', 7, SOFT)

    def save(self, path, dpi=200):
        for ext in ('svg', 'pdf', 'png'):
            self.fig.savefig(f'{path}.{ext}', dpi=dpi, facecolor='white',
                             metadata={'svg': {'Date': None}, 'pdf': {'CreationDate': None}}.get(ext))
        plt.close(self.fig)


def _picture(pg, pic, view, x0, y0, box):
    pg.ax.imshow(pic[f'{view}_rgba'], origin='lower', extent=(x0, x0 + box[1] - box[0], y0, y0 + box[3] - box[2]),
                 interpolation='antialiased', zorder=1)
    for p in pic[f'{view}_edge']:
        pg.line(x0 + p[:, 0] - box[0], y0 + p[:, 1] - box[2], lw=.55, zorder=2, solid_joinstyle='round')
    pg.ax.set(xlim=(0, pg.w), ylim=(0, pg.h))
    pg.ax.set_aspect('equal')


def hand_page(r, pic, person, title, path):
    kind = 'cover and hard parts' if r['covered'] else 'bare hard parts, no skin drawn'
    pg = Page(title, f'Neutral pose, 1:1 on A3, outline of the exported mesh ({kind}). Millimetres from the wrist crease.')
    y0 = 27.
    fx, sx = 27., 240.
    X, Y = lambda x: fx + x - FRONT[0], lambda y: y0 + y - FRONT[2]
    Z = lambda z: sx + z - SIDE[0]
    for x, box in ((fx, FRONT), (sx, SIDE)):
        wide = box[1] - box[0]
        for v in range(0, 201, 50):
            pg.line([x, x + wide], [Y(v)] * 2, GRID, .5, zorder=0)
        pg.ruler(x, Y(0), box[2], box[3], vertical=True, label=50 if x == sx else 10)
        pg.ruler(x - box[0], y0, *box[:2])
    _picture(pg, pic, 'back', fx, y0, FRONT)
    _picture(pg, pic, 'side', sx, y0, SIDE)
    pg.line([fx, fx + FRONT[1] - FRONT[0]], [Y(0)] * 2, INK, .5, dashes=(6, 3), zorder=3)
    pg.line([sx, sx + SIDE[1] - SIDE[0]], [Y(0)] * 2, INK, .5, dashes=(6, 3), zorder=3)
    pg.text(fx, Y(206) + 3, 'Back of the hand', 9, weight='bold')
    pg.text(sx, Y(206) + 3, 'From the thumb side, back of the hand right', 9, weight='bold')
    if person:
        dot = dict(marker='o', ls='', ms=3.4, mfc='white', mec=PERSON, mew=1., zorder=6)
        for d in DIGITS:
            p = person['open' if d == 'thumb' else 'straight'][d]
            pg.line(X(p[:, 0]), Y(p[:, 1]), PERSON, .7, zorder=5)
            pg.ax.plot(X(p[:, 0]), Y(p[:, 1]), **dot)
            if d in ('middle', 'thumb'):
                pg.line(Z(p[:, 2]), Y(p[:, 1]), PERSON, .7, zorder=5)
                pg.ax.plot(Z(p[:, 2]), Y(p[:, 1]), **dot)
            if d != 'thumb':
                u = (p[3] - p[0])[:2] / np.linalg.norm((p[3] - p[0])[:2])
                n = np.array([u[1], -u[0]])
                for k, at in (('pad', (p[2] + p[3]) / 2), ('dip', p[2]), ('pip', p[1])):
                    _width(pg, np.array([X(at[0]), Y(at[1])]), n, u, *person['photo_width'][d][k])
        _width(pg, np.array([X(0), Y(0)]), np.array([1., 0]), np.array([0, 1.]), *person['wrist_width'])
    # Right column: only numbers that belong to this hand
    x, y = 336., 262.
    pg.text(x, y, 'Finger width, mm', 9, weight='bold')
    cols = [('', 0), ('PIP', 27), ('DIP', 41), ('pad', 55), ('target', 70)]
    y -= 6
    for c, dx in cols:
        pg.text(x + dx, y, c, 7.5, SOFT, 'left' if not dx else 'right')
    cap = pad_targets()
    for d in DIGITS:
        y -= 5.6
        S = r['digits'][d]['stations']
        vals = [S[k]['width'] if S[k] else None for k in ('PIP', 'DIP')] + [r['digits'][d]['pad']['widest'], cap[d][0] if d in cap else None]
        pg.text(x, y, d.capitalize(), 8.5)
        for v, (_, dx) in zip(vals, cols[1:]):
            pg.text(x + dx, y, '–' if v is None else f'{v:.1f}', 8.5, ha='right')
    y -= 5
    pg.text(x, y, 'Pad is the widest cut from 35 to 65 % of the last\nbone. Thumb PIP and DIP are its MCP and IP joints.', 7, SOFT, va='top')
    y -= 17
    pg.text(x, y, 'Reach and wrist, mm', 9, weight='bold')
    w = r['wrist_cut'] or {}
    rows = [('Wrist crease to middle tip' if r['covered'] else 'Wrist crease to hard middle tip', f"{r['length']['wrist_to_middle_tip']:.1f}"),
            ('Extra length past the wrist', f"{r['length']['beyond_wrist']:.1f}"),
            ('Width at the crease', f"{w['width']:.1f}" if w else '–'), ('Depth at the crease', f"{w['depth']:.1f}" if w else '–')]
    if person:
        rows += [('Personal length, nominal', f"{person['nominal_length']:.0f}"),
                 ('Personal wrist width', '{:.1f} ± {:.1f}'.format(*person['wrist_width']))]
    for a, b in rows:
        y -= 5.6
        pg.text(x, y, a, 8.5)
        pg.text(x + 70, y, b, 8.5, ha='right')
    if person:
        y -= 12
        pg.ax.plot([x + 2], [y + 1], **dot)
        pg.text(x + 6, y, 'Personal joint and tip landmarks', 8.5)
        y -= 6
        _width(pg, np.array([x + 2, y + 1]), np.array([1., 0]), np.array([0, 1.]), 4, .8)
        pg.text(x + 6, y, 'Personal photo width, pale ends: 95 % range', 8.5)
        y -= 5
        pg.text(x, y, 'Estimates from photos, not caliper values. Fingers are\ndrawn straight, the thumb as in the open-hand photo.\n'
                      'The pad width is drawn mid-pad, its exact place was\nnot recorded. There is no Personal outline to draw.', 7, SOFT, va='top')
    pg.bar(306, 279)
    pg.save(path)


def _width(pg, c, n, u, w, e):
    for s in (-1, 1):
        a, b = c + s * n * (w - e) / 2, c + s * n * (w + e) / 2
        pg.line(*zip(a, b), PERSON, 2.4, alpha=.35, zorder=5)
        m = c + s * n * w / 2
        pg.line(*zip(m - u * 1.6, m + u * 1.6), PERSON, 1.1, zorder=6)
    pg.line(*zip(c - n * w / 2, c + n * w / 2), PERSON, .5, zorder=5)


def _axes(pg, x, y, w, h, xl, yl, xt, yt):
    ax = pg.fig.add_axes((x / pg.w, y / pg.h, w / pg.w, h / pg.h))
    ax.set(xlim=xl, ylim=yl, xticks=xt, yticks=yt)
    ax.grid(color=GRID, lw=.6)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, labelsize=7.5, labelcolor=SOFT)
    for s in ax.spines.values():
        s.set_visible(False)
    return ax


def _split(P):
    """Finger-only rows, with a gap where the skin joins a neighbour or a hinge stands open."""
    Q = P.copy()
    Q[Q[:, 5] > 0, 1:5] = np.nan
    s, w = Q[:, 0], np.nan_to_num(Q[:, 1] + Q[:, 2])
    # A hinge is a dip with full width close by on both sides. A taper has it on one side only.
    side = lambda m: w[m].max(initial=0)
    dip = np.array([min(side((s >= a - 8) & (s <= a)), side((s >= a) & (s <= a + 8))) for a in s])
    Q[w < .93 * dip, 1:5] = np.nan
    return Q


def taper_page(hands, person, title, path):
    """Width and depth along each digit. hands: list of (name, record, colour)."""
    pg = Page(title, 'Cuts square to the bone, measured from the first finger joint (thumb: base joint). Lines break at open hinges and where skin joins the palm or a neighbour.')
    cap = pad_targets()
    for i, d in enumerate(DIGITS):
        x = 20 + i * 79.5
        g = hands[0][1]['digits'][d]['bones']
        J = np.cumsum([0, *g])
        for row, (y, h, lab) in enumerate(((178, 82, 'Width'), (124, 42, 'Depth'))):
            ax = _axes(pg, x, y, 73, h, (-6, 112), (0, 34) if row == 0 else (0, 34), J[:3].round(1), range(0, 35, 10))
            ax.set_xticklabels(('MCP', 'PIP', 'DIP') if d != 'thumb' else ('CMC', 'MCP', 'IP'))
            ax.axvline(J[3], color=HAIR, lw=.6, dashes=(3, 2))
            if row == 0:
                ax.set_title(d.capitalize(), fontsize=10, loc='left', color=INK, weight='bold', pad=5)
                if d in cap:
                    a, b = (J[2] + k * g[2] for k in WINDOW)
                    ax.fill_between([a, b], cap[d][0], 34, color='#d9d9d5', alpha=.55, lw=0)
                    ax.plot([a, b], [cap[d][0]] * 2, color=INK, lw=1.2)
            if i == 0:
                ax.set_ylabel(f'{lab}, mm', fontsize=8, color=SOFT)
            for n, r, c in hands:
                P = _split(np.array(r['digits'][d]['profile']))
                ax.plot(P[:, 0], P[:, 1] + P[:, 2] if row == 0 else P[:, 3] + P[:, 4], color=c, lw=1.5, solid_joinstyle='round')
            if person and row == 1 and d == 'index':
                v, e = person['index_pip_depth']
                ax.errorbar([J[1]], [v], [e], fmt='o', color=INK, ms=3.6, lw=1, zorder=5)
            if person and row == 0:
                D = person['design_width'][d]
                xs = [J[0], J[1], J[2], J[2] + g[2] / 2]
                ax.plot(xs, list(D.values()), color=INK, lw=.8, dashes=(1.5, 1.5), marker='D', ms=3, mfc='white', mew=.8)
                if d in person['photo_width']:
                    V = person['photo_width'][d]
                    xs = [J[1] / 2, J[1], J[2], J[2] + g[2] / 2]
                    v = np.array([V[k] for k in ('proximal', 'pip', 'dip', 'pad')])
                else:
                    xs, v = [J[2]], np.array([person['thumb_ip_width']])
                ax.errorbar(xs, v[:, 0], v[:, 1], fmt='o', color=INK, ms=3.6, lw=1, capsize=0, zorder=5)
    x, y = 20, 107
    for n, r, c in hands:
        pg.line([x, x + 7], [y + 1] * 2, c, 2.2)
        t = pg.text(x + 9, y, n, 8.5)
        x += 17 + len(n) * 1.75
    if person:
        pg.ax.plot([x + 2], [y + 1], 'o', color=INK, ms=3.6)
        pg.text(x + 5, y, 'Personal photo, 95 % range', 8.5)
        pg.ax.plot([x + 54], [y + 1], 'D', mfc='white', mec=INK, ms=3.4, mew=.8)
        pg.text(x + 57, y, 'Preferred slender taper', 8.5)
        x += 98
    pg.line([x, x + 7], [y + 1] * 2, INK, 1.2)
    pg.text(x + 9, y, 'Pad target, limit', 8.5)
    _pad_table(pg, hands, person, cap, 92)
    pg.save(path)


def _pad_table(pg, hands, person, cap, y):
    pg.text(20, y, 'Fingertip pad width, mm', 10, weight='bold')
    pg.text(20, y - 4.6, 'Widest cut from 35 to 65 % of the last bone, then the change against the target.', 7.5, SOFT)
    pg.text(238, y, 'What fixes the width', 10, weight='bold')
    pg.text(238, y - 2.4, 'Hard is the smallest skin outline with no hollow that clears the hard parts, sideways reach only. The last two\ncolumns say how far along the last bone the target width first becomes possible with that skin.', 7.5, SOFT, va='top')
    y -= 13
    X = [20 + 52 + 32 * i for i in range(5)]
    for x, f in zip(X, FINGERS):
        pg.text(x + 16, y, f.capitalize(), 8, SOFT, 'right')
    pg.text(X[4] + 16, y, 'Thumb', 8, SOFT, 'right')
    Z = [238 + 48 + k for k in (0, 25, 50, 75, 103)]
    for x, t in zip(Z, ('Index hard', 'side walls', 'spare room', 'Index 17 from', 'Little 16 from')):
        pg.text(x + 12, y, t, 8, SOFT, 'right')
    rows = [('Target', [f'{cap[f][0]:.0f}' for f in FINGERS] + ['–'], None, None)]
    if person:
        rows.append(('Personal photo', [f"{person['photo_width'][f]['pad'][0]:.1f}" for f in FINGERS] + ['–'], None, None))
        rows.append(('Preferred taper', [f"{person['design_width'][f]['TIP_PAD']:.1f}" for f in FINGERS] + [f"{person['design_width']['thumb']['TIP_PAD']:.1f}"], None, None))
    if hands:
        rows.append(('Approved line', [f'{2 * approved(f, [approved(f)[-1, 0] * WINDOW[0]])[0, 3]:.1f}' for f in FINGERS] + ['–'], None, None))
    for n, r, c in hands:
        v = [r['digits'][d]['pad'] for d in DIGITS]
        k, m = r['digits']['index']['hard'], r['digits']['little']['hard']
        share = lambda q: '–' if q.get('target_possible_from_share') is None else f"{100 * q['target_possible_from_share']:.0f} %"
        extra = [f"{k['taut_outline']:.1f}", '–' if k.get('side_wall') is None else f"{2 * k['side_wall']:.1f}",
                 '–' if k.get('room_left_in_cover') is None else f"{k['room_left_in_cover']:.1f}", share(k), share(m)]
        rows.append((n, [f"{q['widest']:.1f}" + (f"  {q['over']:+.1f}" if 'over' in q else '') for q in v], c, extra))
    odd = [f"{n} {d}: a motor sets this width, its cap alone is {r['digits'][d]['pad']['cover_only']:.1f}." for n, r, c in hands for d in FINGERS
           if r['digits'][d]['pad']['widest'] - r['digits'][d]['pad']['cover_only'] > .3]
    for name, vals, c, extra in rows:
        y -= 5.8
        pg.line([20, 222], [y - 1.8] * 2, GRID, .5)
        if c:
            pg.line([20, 24], [y + 1] * 2, c, 2.2)
        pg.text(26, y, name, 8.5)
        for x, v in zip(X, vals):
            pg.text(x + 16, y, v, 8.5, ha='right')
        if extra:
            pg.line([238, 406], [y - 1.8] * 2, GRID, .5)
            pg.line([238, 242], [y + 1] * 2, c, 2.2)
            pg.text(244, y, name, 8.5)
            for x, v in zip(Z, extra):
                pg.text(x + 12, y, v, 8.5, ha='right')
    pg.text(20, y - 7, '\n'.join(odd), 7.5, SOFT, va='top')


def tips_page(hands, title, path, scale=3.):
    """Fingertip side line and breadth against the approved curve."""
    pg = Page(title, f'{scale:.0f}:1 on A3. Zero is the last joint. Top row: seen from the side, nail right. Bottom row: seen from the back. Black is the approved line.')
    for i, f in enumerate(FINGERS):
        cx = 58 + i * 85
        A = approved(f)
        for y, view in ((160, 'side'), (47, 'back')):
            pg.ruler(cx, y - 7, -12, 12, scale, label=5)
            pg.ruler(cx - 40, y, 0, 27, scale, vertical=True, label=5)
            if view == 'side':
                pg.text(cx - 40, y + 29 * scale, f.capitalize(), 10, weight='bold')
            for n, r, c in hands:
                D = r['digits'][f]
                base = sum(D['bones'][:2])
                P = np.array(D['cover_profile'])
                P = P[P[:, 0] >= base]
                s = P[:, 0] - base
                lo, hi = (-P[:, 4], P[:, 3]) if view == 'side' else (-P[:, 1], P[:, 2])
                pg.line(cx + scale * np.r_[lo, hi[::-1]], y + scale * np.r_[s, s[::-1]], c, 1.3, zorder=3, solid_joinstyle='round')
            m = A[:, 0] >= 0
            lo, hi = (A[m, 2], A[m, 1]) if view == 'side' else (-A[m, 3], A[m, 3])
            pg.line(cx + scale * np.r_[lo, hi[::-1]], y + scale * np.r_[A[m, 0], A[m, 0][::-1]], INK, .9, zorder=4, dashes=(4, 2))
    x, y = 356, 250
    pg.line([x, x + 7], [y + 1] * 2, INK, .9, dashes=(4, 2))
    pg.text(x + 9, y, 'Approved line', 8.5)
    for n, r, c in hands:
        y -= 6
        pg.line([x, x + 7], [y + 1] * 2, c, 2.2)
        pg.text(x + 9, y, n, 8.5)
    y -= 13
    for head, key in (('Palm-side line off the approved, mm', 'palm_side'), ('Nail-side line off the approved, mm', 'nail_side')):
        pg.text(x, y, head, 8.5, weight='bold')
        pg.text(x + 54, y - 5, 'worst, 4 fingers', 7, SOFT, 'right')
        y -= 5
        for n, r, c in hands:
            y -= 5.2
            v = [r['digits'][f]['lip'][key]['most'] for f in FINGERS]
            pg.text(x, y, n, 8.5)
            pg.text(x + 54, y, f'{max(v, key=abs):+.2f}', 8.5, ha='right')
        y -= 9
    pg.text(x, y, 'Nail width, share of finger', 8.5, weight='bold')
    pg.text(x + 54, y - 5, 'middle finger', 7, SOFT, 'right')
    y -= 5
    for n, r, c in hands:
        y -= 5.2
        q = r['digits']['middle'].get('nail')
        pg.text(x, y, n, 8.5)
        pg.text(x + 54, y, '–' if not q else f"{q['width']:.1f} mm  {100 * q['share_of_finger']:.0f} %", 8.5, ha='right')
    y -= 9
    pg.text(x, y, 'Plus is outside the line. The nail plate\nis meant to stand 0.14 mm proud. Only\nthe cover is drawn, so a cap that starts\nlate leaves a gap near the joint.', 7, SOFT, va='top')
    pg.save(path)


def joints_page(person, draw, offsets, title, path):
    """Joint landmarks only. draw: (name, joint model). offsets: result of personal.differences."""
    pg = Page(title, 'Joint centres and model skin tips, 1:1 on A3. Lines join landmarks. They are not finger outlines.')
    side = (-60., 30., *SIDE[2:])
    y0, fx, sx = 27., 27., 236.
    X, Y, Z = lambda x: fx + x - FRONT[0], lambda y: y0 + y - FRONT[2], lambda z: sx + z - side[0]
    for x, box in ((fx, FRONT), (sx, side)):
        for v in range(0, 201, 50):
            pg.line([x, x + box[1] - box[0]], [Y(v)] * 2, GRID, .5, zorder=0)
        pg.ruler(x, Y(0), box[2], box[3], vertical=True, label=50 if x == sx else 10)
        pg.ruler(x - box[0], y0, *box[:2])
    pg.text(fx, Y(206) + 3, 'Back of the hand', 9, weight='bold')
    pg.text(sx, Y(206) + 3, 'From the thumb side: middle finger and thumb', 9, weight='bold')
    items = [('Personal, thumb from open-hand photo', {d: person['open' if d == 'thumb' else 'straight'][d] for d in DIGITS}, INK, 'o')]
    items += [(n, {d: g[d].points for d in DIGITS}, c, m) for (n, g), c, m in zip(draw, SERIES, 's^D')]
    for n, P, c, m in items:
        mark = dict(marker=m, ls='', ms=3.6, mfc='white', mec=c, mew=1.1, zorder=4)
        for p in P.values():
            pg.line(X(p[:, 0]), Y(p[:, 1]), c, .9, zorder=3)
            pg.ax.plot(X(p[:, 0]), Y(p[:, 1]), **mark)
        for d in ('middle', 'thumb'):
            pg.line(Z(P[d][:, 2]), Y(P[d][:, 1]), c, .9, zorder=3)
            pg.ax.plot(Z(P[d][:, 2]), Y(P[d][:, 1]), **mark)
    x, y = 338., 262.
    for n, _, c, m in items:
        pg.ax.plot([x + 2], [y + 1], m, ms=4, mfc='white', mec=c, mew=1.2)
        pg.text(x + 6, y, n, 8.5)
        y -= 5.6
    y -= 5
    pg.text(x, y, 'Model skin tip minus Personal, mm', 9, weight='bold')
    y -= 5
    for h, dx in (('to little', 40), ('reach', 55), ('to back', 70)):
        pg.text(x + dx, y, h, 7, SOFT, 'right')
    for n, T in offsets.items():
        y -= 6.5
        pg.text(x, y, n, 7.5, SOFT)
        for d in DIGITS:
            y -= 4.8
            pg.text(x, y, d.capitalize(), 8.5)
            for v, dx in zip(T[d]['tip'], (40, 55, 70)):
                pg.text(x + dx, y, f'{v:+.1f}' if v else '0.0', 8.5, ha='right')
    pg.bar(306, 279)
    pg.save(path)
