"""CPU-only shaded previews: z-buffer raster, area-light shading and screen-space occlusion. No GPU, no window."""
from __future__ import annotations
import numpy as np
from numba import njit
from PIL import Image
from scipy.ndimage import gaussian_filter, zoom


@njit(cache=True, fastmath=True)
def _raster(P, N, C, F, w, h, zb, nb, cb):
    for t in range(F.shape[0]):
        a, b, c = F[t]; x0, y0 = P[a, 0], P[a, 1]; x1, y1 = P[b, 0], P[b, 1]; x2, y2 = P[c, 0], P[c, 1]
        A = (x1-x0)*(y2-y0)-(x2-x0)*(y1-y0)
        if abs(A) < 1e-12: continue
        for j in range(max(int(np.ceil(min(y0, y1, y2))), 0), min(int(max(y0, y1, y2)), h-1)+1):
            for i in range(max(int(np.ceil(min(x0, x1, x2))), 0), min(int(max(x0, x1, x2)), w-1)+1):
                u = ((x1-i)*(y2-j)-(x2-i)*(y1-j))/A; v = ((x2-i)*(y0-j)-(x0-i)*(y2-j))/A; q = 1-u-v
                if u < -1e-9 or v < -1e-9 or q < -1e-9: continue
                z = u*P[a, 2]+v*P[b, 2]+q*P[c, 2]
                if z > zb[j, i]:
                    zb[j, i] = z
                    for k in range(3): nb[j, i, k] = u*N[a, k]+v*N[b, k]+q*N[c, k]; cb[j, i, k] = C[t, k]
                    cb[j, i, 3] = C[t, 3]


def camera(az, el, roll=0.):
    """Rows right, up, towards viewer. az 0 looks at the back of the hand (+Z), 90 at the little side; fingers up."""
    a, e, r = np.radians([az, el, roll]); f = np.array([np.sin(a)*np.cos(e), np.sin(e), np.cos(a)*np.cos(e)]); u = np.array([0, 1., 0]); x = np.cross(u, f); x /= np.linalg.norm(x); y = np.cross(f, x)
    return np.stack([np.cos(r)*x+np.sin(r)*y, -np.sin(r)*x+np.cos(r)*y, f])


def render(meshes, az, el, size=(1100, 1400), roll=0., center=None, span=None, ss=2, bg=(.075, .085, .10), persp=900.):
    """meshes: list of (v, f, normals or None, rgb, gloss). Returns PIL image."""
    from contour.glove.surface import normals
    R = camera(az, el, roll); w, h = size[0]*ss, size[1]*ss; allv = np.concatenate([m[0] for m in meshes])@R.T
    lo, hi = allv.min(0), allv.max(0); c = (lo+hi)/2 if center is None else R@np.asarray(center, float); sp = max((hi[1]-lo[1])*1.08, (hi[0]-lo[0])*1.08*h/w) if span is None else span
    zb = np.full((h, w), -1e9); nb = np.zeros((h, w, 3)); cb = np.zeros((h, w, 4)); s = h/sp
    for v, f, n, rgb, gl in meshes:
        n = normals(v, f) if n is None else n; p = v@R.T-c; k = persp/(persp-p[:, 2]); P = np.stack([w/2+p[:, 0]*k*s, h/2-p[:, 1]*k*s, p[:, 2]*s], 1)
        col = np.asarray(rgb, float); col = np.broadcast_to(np.r_[col, gl], (len(f), 4)) if col.ndim == 1 else np.c_[col, np.full(len(f), gl)]
        _raster(P, n@R.T, np.ascontiguousarray(col), f.astype(np.int64), w, h, zb, nb, cb)
    m = zb > -1e8; n = nb/np.maximum(np.linalg.norm(nb, axis=2, keepdims=True), 1e-9); n[n[..., 2] < 0] *= -1; z = np.where(m, zb, zb[m].min()-40*s)
    L = 0.
    for d, e, p in (((-.62, .55, .56), .80, 1.), ((.85, .15, .35), .24, 1.), ((0, .2, 1.), .16, 1.), ((.3, -.9, .2), .07, 1.)):
        d = np.array(d)/np.linalg.norm(d); L = L+e*np.clip((n@d+.18)/1.18, 0, 1)**1.25
    occ = 0.
    for rad, wt in ((1.2, .5), (4., .5), (11., .45)):
        q = rad*s; b = gaussian_filter(z, q*.7); occ = occ+wt*np.clip((b-z)/q-.05, 0, 1.2)
    ao = np.exp(-1.25*occ); H = np.array([-.42, .42, .8]); H /= np.linalg.norm(H); g = cb[..., 3]
    spec = g*(.55*np.clip(n@H, 0, 1)**38+.18*(1-np.clip(n[..., 2], 0, 1))**3)
    img = cb[..., :3]*(L*ao)[..., None]+(spec*ao)[..., None]; yy = np.linspace(0, 1, h)[:, None, None]
    back = np.array(bg)*(1.25-.5*yy); img = np.where(m[..., None], img, back); img = np.clip(img, 0, None); img = img/(1+.18*img**2)
    a = (np.clip(img, 0, 1)**(1/2.2)*255).astype(np.uint8)
    return Image.fromarray(a).resize(size, Image.LANCZOS)


SKIN, NAIL = ((.80, .80, .785), .10), ((.83, .815, .80), .75)


def sheet(images, cols, pad=0):
    w, h = images[0].size; r = -(-len(images)//cols); S = Image.new('RGB', (cols*w, r*h))
    for i, im in enumerate(images): S.paste(im, ((i % cols)*w, (i//cols)*h))
    return S
