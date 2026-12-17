#!/usr/bin/env python3
"""V2: procedural terrain textures for the snow mountain.

Writes palettized PS2 textures to res/textures/v2_*.png and
inc/racer_terrain_tex_data.hpp (8-bit indices + PS2-swizzled 16x16
RGBA32 CLUT, alpha 0x80 = opaque, same layout as scripts/gen_textures.py),
embedded in the ELF. Also writes shots/v2_contact_sheet.png.

All textures are periodic (tile seamlessly) and built from periodic noise
only, so there is no landmark feature that gives the repeat away.

Colour convention (see inc/racer_terrain_tex.hpp):
  colour textures  average display colour, GS modulate with vertex 128 = 1.0
  detail           mean 128 (neutral), high-pass grain for close range

Snow/dirt blending is per vertex (see inc/racer_terrain_tex.hpp), so no
blend-weight texture is needed.
Usage: python3 scripts/gen_terrain_textures.py
"""
import os
import numpy as np
from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHOTS = os.path.join(ROOT, 'shots')


def lattice(n, cells, rng):
    """Periodic value noise: cells x cells random lattice, smoothstep."""
    g = rng.random((cells, cells))
    t = np.arange(n) * cells / n
    i0 = np.floor(t).astype(int)
    f = t - i0
    f = f * f * (3 - 2 * f)
    i1 = (i0 + 1) % cells
    i0 %= cells
    a = g[np.ix_(i0, i0)]
    b = g[np.ix_(i0, i1)]
    c = g[np.ix_(i1, i0)]
    d = g[np.ix_(i1, i1)]
    fx = f[None, :]
    fy = f[:, None]
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy


def fbm(n, base, octaves, rng, gain=0.5):
    out = np.zeros((n, n))
    amp, tot, cells = 1.0, 0.0, base
    for _ in range(octaves):
        if cells > n:
            break
        out += amp * lattice(n, cells, rng)
        tot += amp
        amp *= gain
        cells *= 2
    out /= tot
    return (out - out.min()) / (out.max() - out.min() + 1e-9)


def norm01(a):
    return (a - a.min()) / (a.max() - a.min() + 1e-9)


def tint(lum, base, shade_rgb, light_rgb):
    """Map luminance 0..1 to a colour ramp shade->base->light."""
    lum = np.clip(lum, 0, 1)[..., None]
    base = np.array(base, float)
    sh = np.array(shade_rgb, float)
    li = np.array(light_rgb, float)
    lo = sh + (base - sh) * (lum / 0.5)
    hi = base + (li - base) * ((lum - 0.5) / 0.5)
    return np.where(lum < 0.5, lo, hi)


def rescale_mean(rgb, target):
    """Shift so the mean colour equals target (keeps authored colour)."""
    m = rgb.reshape(-1, 3).mean(0)
    return np.clip(rgb + (np.array(target) - m), 0, 255)


def snow(n=128):
    # One tile = 8 world units (~6.6 m). v2-tile-repeat: the tile carries
    # only small, statistically even detail (isotropic grain at 1/8..1/32 of
    # the tile plus a faint warped wind ripple) and everything below 4 cycles
    # per tile is cut in the FFT, so no drift or blotch repeats every 8 units
    # and the far ground has no grid. Large-scale variation comes from the
    # vertex light instead (racer_ground lowFreqAt, world-anchored, not
    # periodic). Contrast is low: the game CLUT doubles it again.
    rng = np.random.default_rng(101)
    y, x = np.mgrid[0:n, 0:n] / n
    def z(a):
        a = a - a.mean()
        return a / (a.std() + 1e-9)
    fine = z(fbm(n, 8, 3, rng, gain=0.55))
    warp = fbm(n, 4, 2, rng) - 0.5
    th = 2 * np.pi * (6 * y + 2 * x + 1.5 * warp)
    rip = np.sin(th) + 0.35 * np.sin(2 * th)
    p = fine + 0.35 * z(rip)
    F = np.fft.fft2(p)
    k = np.fft.fftfreq(n) * n
    F[np.sqrt(k[None, :] ** 2 + k[:, None] ** 2) < 4] = 0
    p = z(np.real(np.fft.ifft2(F)))
    p = z(np.where(p > 0, 0.6 * p, p))               # small highlights
    base = np.array([226.0, 220.0, 236.0])
    amp = np.array([0.025, 0.025, 0.0175])           # shadows lean blue
    rgb = base[None, None, :] * (1 + p[..., None] * amp[None, None, :])
    return rescale_mean(np.clip(rgb, 0, 255), (226, 220, 236))


def dug_snow(n=128):
    rng = np.random.default_rng(202)
    clod = fbm(n, 10, 3, rng)
    big = fbm(n, 3, 2, rng)
    y, x = np.mgrid[0:n, 0:n] / n
    warp = fbm(n, 3, 2, rng) - 0.5
    # Bucket / track scrape grooves, diagonal and broken up.
    scr = 0.5 + 0.5 * np.sin(2 * np.pi * (9 * x + 3 * y + 3.2 * warp + 1.5 * (fbm(n, 12, 2, rng) - 0.5)))
    scr = np.where(scr < 0.35, scr * 0.6, scr)
    grain = rng.random((n, n))
    brk = fbm(n, 5, 2, rng)
    lum = 0.50 + 0.26 * (clod - 0.5) + 0.12 * (big - 0.5) + 0.14 * (scr - 0.5) * (0.3 + brk) + 0.14 * (grain - 0.5)
    rgb = tint(lum, (206, 204, 222), (140, 140, 180), (244, 243, 252))
    return rescale_mean(rgb, (202, 200, 220))


def dirt(n=128):
    rng = np.random.default_rng(303)
    base = fbm(n, 5, 4, rng)
    fine = fbm(n, 16, 2, rng)
    grain = rng.random((n, n))
    lum = 0.50 + 0.30 * (base - 0.5) + 0.22 * (fine - 0.5) + 0.16 * (grain - 0.5)
    rgb = tint(lum, (126, 98, 76), (70, 52, 40), (176, 146, 116))
    # Pebbles: small bright/dark dots with a 1 px shadow, wrapped.
    for _ in range(70):
        cy, cx = rng.integers(0, n, 2)
        r = int(rng.integers(1, 3))
        tone = rng.choice([1.25, 1.15, 0.72])
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dy * dy + dx * dx <= r * r:
                    rgb[(cy + dy) % n, (cx + dx) % n] *= tone
        rgb[(cy + r + 1) % n, cx] *= 0.8
    return rescale_mean(rgb, (128, 98, 78))


def rock(n=128):
    rng = np.random.default_rng(404)
    # Fractured rock: Worley-like cell edges from periodic feature points.
    pts = rng.random((70, 2)) * n
    y, x = np.mgrid[0:n, 0:n]
    d1 = np.full((n, n), 1e9)
    d2 = np.full((n, n), 1e9)
    cid = np.zeros((n, n), int)
    for k, (py, px) in enumerate(pts):
        dy = np.abs(y - py); dy = np.minimum(dy, n - dy)
        dx = np.abs(x - px); dx = np.minimum(dx, n - dx)
        d = np.sqrt(dy * dy + dx * dx)
        closer = d < d1
        d2 = np.where(closer, d1, np.minimum(d2, d))
        cid = np.where(closer, k, cid)
        d1 = np.where(closer, d, d1)
    edge = norm01(d2 - d1)
    facet = rng.random(len(pts))[cid]
    strata = fbm(n, 6, 3, rng)
    grain = rng.random((n, n))
    crack = np.clip(edge * 3.0, 0, 1)
    lum = 0.40 + 0.20 * crack + 0.20 * (facet - 0.5) + 0.24 * (strata - 0.5) + 0.14 * (grain - 0.5)
    rgb = tint(lum, (122, 120, 132), (62, 60, 74), (184, 182, 194))
    return rescale_mean(rgb, (118, 116, 128))


def detail(n=64):
    rng = np.random.default_rng(505)
    g = 0.45 * rng.random((n, n)) + 0.55 * fbm(n, 16, 2, rng)
    g = g - g.mean()
    g = g / (np.abs(g).max() + 1e-9)
    v = np.clip(128 + g * 22, 0, 255)
    return np.stack([v, v, v], -1)


def weights(n=128):
    rng = np.random.default_rng(606)
    ch = []
    for base in (4, 6, 5, 8):
        a = fbm(n, base, 3, rng)
        a = 128 + (a - a.mean()) * 200
        ch.append(np.clip(a, 40, 216))
    return np.stack(ch, -1)


def quantize(rgb, colors=256):
    im = Image.fromarray(np.clip(rgb + 0.5, 0, 255).astype(np.uint8), 'RGB')
    return im.quantize(colors=colors, method=Image.MEDIANCUT, dither=Image.Dither.NONE)


def clut_and_idx(p):
    pal = p.getpalette()[:256 * 3]
    pal += [0] * (768 - len(pal))
    clut = [[pal[i * 3], pal[i * 3 + 1], pal[i * 3 + 2], 0x80] for i in range(256)]
    for i in range(256):  # CSM1 swizzle, as Tyra's PngLoader
        if (i & 0x18) == 8:
            clut[i], clut[i + 8] = clut[i + 8], clut[i]
    return clut, list(p.getdata())


def carr(name, vals, per=32):
    out = ['alignas(128) static const unsigned char %s[%d] = {' % (name, len(vals))]
    for r in range(0, len(vals), per):
        out.append('  ' + ','.join(str(v) for v in vals[r:r + per]) + ',')
    out.append('};')
    return '\n'.join(out)


def emit_colour(name, rgb, colors=256):
    p = quantize(rgb, colors)
    os.makedirs(os.path.join(ROOT, 'res', 'textures'), exist_ok=True)
    p.save(os.path.join(ROOT, 'res', 'textures', 'v2_%s.png' % name.lower()))
    clut, idx = clut_and_idx(p)
    n = p.size[0]
    s = '// %s: %dx%d 8-bit\n' % (name, n, n)
    s += carr('kTT%sIdx' % name, idx) + '\n'
    s += carr('kTT%sClut' % name, [v for c in clut for v in c]) + '\n'
    return s, p.convert('RGB')


def tile(im, k):
    w, h = im.size
    out = Image.new(im.mode, (w * k, h * k))
    for j in range(k):
        for i in range(k):
            out.paste(im, (i * w, j * h))
    return out


def seam_error(im):
    a = np.asarray(im.convert('RGB'), float)
    # Wrap difference vs typical neighbour difference.
    wrap = np.abs(a[:, 0] - a[:, -1]).mean() + np.abs(a[0] - a[-1]).mean()
    inner = np.abs(np.diff(a, axis=1)).mean() + np.abs(np.diff(a, axis=0)).mean()
    return wrap / 2, inner / 2


def vram_words(w, h, bpp):
    # GS stores textures in 256-byte blocks; 8-bit: 16x16 texels per block in
    # pages of 128x64. Use the page-rounded size Tyra allocates.
    if bpp == 8:
        pw, ph = 128, 64
    else:
        pw, ph = 128, 128
    W = (w + pw - 1) // pw * pw
    H = (h + ph - 1) // ph * ph
    return W * H * bpp // 8


def main():
    os.makedirs(SHOTS, exist_ok=True)
    parts = ['#pragma once', '// Generated by scripts/gen_terrain_textures.py (V2). Do not edit.',
             'namespace Racer {', 'namespace TerrainTexData {', '']
    made = []
    report = []
    for name, rgb in (('Snow', snow()), ('DugSnow', dug_snow()), ('Dirt', dirt()), ('Rock', rock()),
                      ('Detail', detail())):
        s, im = emit_colour(name, rgb)
        parts.append(s)
        made.append((name, im))
        w, h = im.size
        ncol = len(set(im.getdata()))
        wr, inn = seam_error(im)
        mean = np.asarray(im, float).reshape(-1, 3).mean(0)
        report.append('%-8s %3dx%-3d 8-bit colours=%3d mean=(%3.0f,%3.0f,%3.0f) texels=%5d B vram~%5d B (+1024 CLUT) seam/inner=%.2f/%.2f'
                      % (name, w, h, ncol, mean[0], mean[1], mean[2], w * h, vram_words(w, h, 8), wr, inn))
    parts += ['}  // namespace TerrainTexData', '}  // namespace Racer', '']
    with open(os.path.join(ROOT, 'inc', 'racer_terrain_tex_data.hpp'), 'w') as f:
        f.write('\n'.join(parts))

    # Contact sheet: left the single tile (2x nearest), right a 3x3 tiling.
    cell = 256
    rows = made
    sheet = Image.new('RGB', (cell + 16 + cell * 3 // 2 + 140, len(rows) * (cell + 12) + 12), (40, 40, 48))
    d = ImageDraw.Draw(sheet)
    for r, (name, im) in enumerate(rows):
        y = 12 + r * (cell + 12)
        sheet.paste(im.resize((cell, cell), Image.NEAREST), (130, y))
        t = tile(im, 3).resize((cell * 3 // 2, cell * 3 // 2), Image.BILINEAR)
        sheet.paste(t, (130 + cell + 16, y))
        d.text((8, y + cell // 2), '%s\n%dx%d' % (name, im.size[0], im.size[1]), fill=(230, 230, 240))
    d.text((130, 0), 'single tile', fill=(230, 230, 240))
    d.text((130 + cell + 16, 0), '3x3 tiled (seams should be invisible)', fill=(230, 230, 240))
    sheet.save(os.path.join(SHOTS, 'v2_contact_sheet.png'))
    print('\n'.join(report))


if __name__ == '__main__':
    main()
