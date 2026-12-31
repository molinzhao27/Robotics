"""Draw the assembly pictures into guide/. CPU only, about a minute."""
from __future__ import annotations

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

import cad as C
import export as E
import frames as K
import render as R

OUT = K.HERE / 'guide'
SHELL, LINK, THUMB, STEEL, NUT = '#ECE7DC', '#F0A34A', '#7FB2C9', '#5A6068', '#C9A227'
INK = (35, 38, 42)


def font(size):
    for f in ('/System/Library/Fonts/Helvetica.ttc', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def tint(name):
    if name in ('palm', 'wrist', 'stand', 'gauge'):
        return SHELL
    if name.startswith('thumb'):
        return THUMB if name[6] in '24' else SHELL
    return LINK if name.split('_')[1] in '13' else SHELL


def hardware(s):
    return [(E.mesh(x), c) for x, c in zip(C.screw_solids(s), (STEEL, NUT))]


class Shot(R.Scene):
    """Scene that remembers labels in 3D and draws them after shading."""

    def __init__(self, R_, size, scale=None, margin=(26, 48)):
        self.args, self.fixed, self.margin = (R_, size), scale, margin
        self.queue, self.notes = [], []

    def add(self, v, f, color):
        self.queue.append((np.asarray(v, float), f, color))

    def part(self, name, T, off=(0, 0, 0)):
        m = E.as_mesh(E.kit()[name], np.asarray(T))
        self.add(m.vertices + np.asarray(off, float), m.faces, tint(name))

    def screw(self, s, T, pull=0., nut_pull=None):
        """pull slides the screw back out along its own axis, the nut the other way."""
        axis = (T @ s.T)[:3, 2]
        for (m, c), d in zip(hardware(s), (-pull, pull if nut_pull is None else nut_pull)):
            m = m.copy().apply_transform(T)
            self.add(m.vertices + axis * d, m.faces, c)

    def note(self, p, text, dx, dy):
        self.notes.append((np.asarray(p, float), text, dx, dy))

    def finish(self, title=''):
        # Frame whatever was added, then draw.
        R_, size = self.args
        q = np.concatenate([v @ R_.T for v, _, _ in self.queue])[:, :2]
        lo, hi = q.min(0), q.max(0)
        k = self.fixed or min((np.array(size) - 2 * np.array(self.margin)) / (hi - lo))
        super().__init__(R_, k, size, (lo + hi) / 2)
        for v, f, c in self.queue:
            super().add(v, f, c)
        im = self.image()
        d = ImageDraw.Draw(im)
        for p, text, dx, dy in self.notes:
            x, y = self.project(p)[0, :2] / self.ss
            tx, ty = x + dx, y + dy
            d.line([(x, y), (tx, ty)], fill=INK, width=2)
            d.ellipse([x - 3, y - 3, x + 3, y + 3], fill=INK)
            d.text((tx + (4 if dx >= 0 else -4), ty), text, fill=INK, font=font(17), anchor='lm' if dx >= 0 else 'rm')
        if title:
            d.text((14, 12), title, fill=INK, font=font(21))
        return im


def row(images, path):
    w, h = sum(i.width for i in images), max(i.height for i in images)
    out, x = Image.new('RGB', (w, h), 'white'), 0
    for i in images:
        out.paste(i, (x, 0))
        x += i.width
    out.save(path, optimize=True)
    print(path.name, out.size)


def whole(pose, direction, title, size=(430, 600), up=(0, 1, 0)):
    s, F = Shot(R.view(direction, up), size, 2.4), K.frames(pose)
    for n, r in E.kit().items():
        if not (n.endswith('short') or n in ('stand', 'gauge')):
            s.part(n, F[r['link']])
    return s.finish(title)


def hero():
    row([whole('open', (0, 0, 1), 'Back'), whole('open', (0, 0, -1), 'Palm'), whole('rest', (-.75, .15, .65), 'Rest'),
         whole('pinch_index', (-.8, .3, -.6), 'Index pinch'),
         whole('fist', (-.5, .3, -.8), 'Thumb first, then curl')], OUT / 'hand.png')


def by_joint():
    return {s.joint or s.name: s for s in C.screws()}


def hinge():
    """Test plate parts, exploded, then closed and bent."""
    J, I = by_joint(), np.eye(4)
    s = J['index_dip']
    T1 = np.array(K.JOINTS['index_dip']['origin'])
    ims = []
    a = Shot(R.view((.5, -.3, .8), (-1, 0, .3)), (820, 440), None, (60, 90))
    a.part('index_3_middle', I)
    a.part('index_4_tip', T1, (0, 26, 0))
    a.screw(s, I, 17.)
    a.note((-27, 25.2, 0), 'M3 x 16 screw', 60, -10)
    a.note((26, 25.2, 0), 'M3 locknut, plain side first', 60, 20)
    a.note((-8, 6, 8), 'I3', -40, -60)
    a.note((-5, 66, 8), 'I4', 40, -50)
    ims.append(a.finish('Explode'))
    b = Shot(R.view((.5, -.3, .8), (-1, 0, .3)), (380, 440), 5.6)
    T2 = T1 @ K.rot((-1, 0, 0), 45)
    b.part('index_3_middle', I)
    b.part('index_4_tip', T2)
    b.screw(s, I)
    ims.append(b.finish('Closed, 45 degrees'))
    row(ims, OUT / 'hinge.png')


def finger():
    """One finger laid out along its length."""
    J, F = by_joint(), K.frames('neutral')
    inv = np.linalg.inv(F['index_spread'])
    s = Shot(R.view((.5, -.3, .8), (-1, 0, .3)), (1180, 380), None, (30, 60))
    gap = {'index_1_knuckle': 0, 'index_2_proximal': 22, 'index_3_middle': 44, 'index_4_tip': 66}
    names = {'index_1_knuckle': 'I1', 'index_2_proximal': 'I2', 'index_3_middle': 'I3', 'index_4_tip': 'I4'}
    for n, g in gap.items():
        T = inv @ F[E.kit()[n]['link']]
        s.part(n, T, (0, g, 0))
        s.note(T[:3, 3] + (0, g + 8, 8.9), names[n], 0, 92)
    for joint, g in (('index_mcp', 0), ('index_pip', 22), ('index_dip', 44)):
        q = J[joint]
        T = K.shift(0, g, 0) @ inv @ F[q.link]
        s.screw(q, T, 16.)
    row([s.finish('One finger: three M3 x 16, three locknuts. Marks I, M, R, L and 1 to 4.')], OUT / 'finger.png')


def thumb():
    J, F = by_joint(), K.frames('neutral')
    inv = np.linalg.inv(F['thumb_opposition'])
    s = Shot(R.view((.5, -.3, .8), (-1, 0, .3)), (1180, 420), None, (30, 60))
    parts = ['thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal', 'thumb_4_tip']
    for i, n in enumerate(parts):
        T = inv @ F[E.kit()[n]['link']]
        s.part(n, T, (0, 22 * i, 0))
        s.note(T[:3, 3] + (0, 22 * i + 6, 8), f'T{i + 1}', 0, 104)
    for joint, g in (('thumb_cmc', 1), ('thumb_mcp', 1), ('thumb_ip', 2)):
        q = J[joint]
        s.screw(q, K.shift(0, 22 * g, 0) @ inv @ F[q.link], 16.)
    row([s.finish('Thumb: three M3 x 16, three locknuts. T2 has a fork at both ends.')], OUT / 'thumb.png')


def join():
    """Digits go up onto the palm shelves, screws come down from the back."""
    J, F = by_joint(), K.frames('neutral')
    s = Shot(R.view((-.72, -.42, .55), (0, 0, 1)), (1180, 620), None, (30, 60))
    for n, r in E.kit().items():
        if n.endswith('short') or n in ('stand', 'gauge'):
            continue
        d = n.split('_')[0]
        off = np.zeros(3)
        if d in K.DIGITS:
            off = -F['thumb_opposition' if d == 'thumb' else f'{d}_spread'][:3, 2] * 34
        if n == 'wrist':
            off = np.array([0, -26., 0])
        s.part(n, F[r['link']], off)
    for d in K.DIGITS:
        q = J['thumb_opposition' if d == 'thumb' else f'{d}_spread']
        s.screw(q, F['palm'], 24., 52.)
    for n in ('wrist_screw_a', 'wrist_screw_b'):
        s.screw(J[n], F['palm'], 58., 0.)
    s.note((-31.7, 68.5, 36), 'five M3 x 12, from the back', -30, -50)
    s.note((-14, -64, 0), 'two M3 x 16', -10, 60)
    row([s.finish('Palm: slide each digit up, add one screw')], OUT / 'palm.png')


def plates():
    ims = []
    for p, names in E.PLATES.items():
        s = Shot(R.view((-.12, -.6, .8), (0, 1, 0)), (400, 330), None, (10, 34))
        for n, (x, y) in E.pack(names, E.kit()).items():
            m = E.print_mesh(E.kit()[n])
            s.add(m.vertices + (x - 130, y - 130, 0), m.faces, tint(n))
        bed = trimesh.creation.box((200, 200, .4)).apply_translation((0, 0, -.25))
        s.add(bed.vertices, bed.faces, '#C9CED2')
        ims.append(s.finish(p.replace('_', ' ')))
    w, h = ims[0].size
    out = Image.new('RGB', (w * 3, h * 2), 'white')
    for i, im in enumerate(ims):
        out.paste(im, (i % 3 * w, i // 3 * h))
    out.save(OUT / 'plates.png', optimize=True)
    print('plates.png', out.size)


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True)
    for f in (hero, hinge, finger, thumb, join, plates):
        f()
