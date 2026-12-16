# Host-side mock of textured terrain (not the game): planar world UVs, lit by slope.
import numpy as np
from PIL import Image, ImageDraw
T = {k: np.asarray(Image.open('res/textures/v2_%s.png' % k).convert('RGB'), float) for k in ('snow','dugsnow','dirt','rock','detail')}
W, H = 804, 560
eye = np.array([0.0, 4.0, -2.0]); pitch = 0.55
f = 420.0
def sample(tex, u, v):
    n = tex.shape[0]
    x = u * n; y = v * n
    x0 = np.floor(x).astype(int); y0 = np.floor(y).astype(int)
    fx = (x - x0)[..., None]; fy = (y - y0)[..., None]
    a = tex[y0 % n, x0 % n]; b = tex[y0 % n, (x0 + 1) % n]
    c = tex[(y0 + 1) % n, x0 % n]; d = tex[(y0 + 1) % n, (x0 + 1) % n]
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy
def height(x, z):
    h = 0.6 * np.sin(x * 0.15) * np.cos(z * 0.11)
    # trench along x around z=14, width 3, depth 1.6, with pile beside it
    tr = np.exp(-((z - 14.0) / 1.6) ** 4)
    pile = np.exp(-((z - 18.0) / 1.4) ** 2) * 0.9
    return h - 1.6 * tr + pile, 1.6 * tr
img = np.zeros((H, W, 3))
sky = np.array([150, 180, 225])
for py in range(H):
    for_x = None
    sx = (np.arange(W) - W / 2) / f
    sy = (py - H / 2) / f
    # ray dir in camera
    dy = -sy * np.cos(pitch) + (-1) * 0  # placeholder
    dyr = -sy * np.cos(pitch) - np.sin(pitch)
    dzr = -sy * np.sin(pitch) + np.cos(pitch)
    dxr = sx
    # march
    t = np.full(W, 0.5); hit = np.zeros(W, bool)
    for _ in range(90):
        px = eye[0] + dxr * t; pyy = eye[1] + dyr * t; pz = eye[2] + dzr * t
        h, _c = height(px, pz)
        newhit = (~hit) & (pyy < h)
        hit |= newhit
        t = np.where(hit, t, t * 1.06 + 0.02)
    px = eye[0] + dxr * t; pyy = eye[1] + dyr * t; pz = eye[2] + dzr * t
    h, cut = height(px, pz)
    e = 0.1
    hx, _ = height(px + e, pz); hz, _ = height(px, pz + e)
    dhx = (hx - h) / e; dhz = (hz - h) / e
    nl = np.sqrt(dhx ** 2 + 1 + dhz ** 2)
    d = np.clip((-dhx * -0.459 + 0.816 - dhz * 0.408) / nl, 0, 1)
    light = 0.62 + 0.40 * d
    cool = (1 - d) * 0.22
    slope = np.sqrt(dhx ** 2 + dhz ** 2)
    tile = 4.0
    u = px / tile; v = pz / tile
    snow = sample(T['snow'], u, v); dug = sample(T['dugsnow'], u, v)
    dirt = sample(T['dirt'], u, v); rock = sample(T['rock'], u, v)
    det = sample(T['detail'], u * 4, v * 4) / 128.0
    wdug = np.clip(cut / 0.4, 0, 1)
    wdirt = np.clip((cut - 0.8) / 0.8, 0, 1)
    wrock = np.clip((slope - 0.75) * 2.5, 0, 1) * (1 - wdug)
    col = snow * (1 - wdug)[..., None] + dug * wdug[..., None]
    col = col * (1 - wdirt)[..., None] + dirt * wdirt[..., None]
    col = col * (1 - wrock)[..., None] + rock * wrock[..., None]
    fade = np.clip((40 - t) / 28, 0, 1)
    col = col * (1 + (det - 1) * 0.6 * fade[..., None])
    col = col * light[..., None]
    col[..., 0] *= 1 - cool; col[..., 1] *= 1 - cool * 0.55; col[..., 2] *= 1 + cool * 0.2
    fog = np.clip((t - 60) / 80, 0, 0.8)[..., None]
    col = col * (1 - fog) + sky * fog
    col = np.where(hit[:, None], col, sky * (1.0 - 0.25 * (py / H)))
    img[py] = col
out = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8))
d = ImageDraw.Draw(out)
d.rectangle([0, 0, W, 18], fill=(20, 20, 28))
d.text((6, 4), 'V2 mock-up (host render, NOT the game): snow + trench with dug snow and dirt floor, rock on steep faces', fill=(240, 240, 240))
out.save('shots/v2_mockup_terrain.png')
print('ok')
