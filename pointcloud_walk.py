#!/usr/bin/env python3
"""pointcloud walk -- terminal version.

A procedurally "scanned" forest path drawn as points into a character grid
(24-bit ANSI colour, z-buffer, character by accumulated density). The camera
walks the path; periodically the world twists into a vortex and unwinds; hard
cuts to a tunnel push-in and a raised verge view, then the cycle repeats.

The forest layout uses the same seeded generator as the three.js page
(ThreeJS/ThreeJSDottedPointCloudWalk/index.html), so both versions show the same
trees, bushes and path. Only the number of
points scattered over that layout differs.

Pure standard library.

    python3 pointcloud_walk.py               # interactive: space pause, r restart, q quit
    python3 pointcloud_walk.py --at 7        # print one frame at t = 7 s and exit
    python3 pointcloud_walk.py --bench 120   # time 120 frames at 120x40 (no output)
"""

import argparse
import math
import os
import select
import shutil
import signal
import sys
import time

M32 = 0xFFFFFFFF
TAU = math.pi * 2


# ---------------------------------------------------------------------------
# Deterministic helpers (1:1 with the web version)
# ---------------------------------------------------------------------------
def imul(a, b):
    return ((a & M32) * (b & M32)) & M32


def mulberry32(seed):
    state = [seed & M32]

    def rnd():
        a = (state[0] + 0x6D2B79F5) & M32
        state[0] = a
        t = imul(a ^ (a >> 15), 1 | a)
        t = ((t + imul(t ^ (t >> 7), 61 | t)) & M32) ^ t
        return ((t ^ (t >> 14)) & M32) / 4294967296.0

    return rnd


def hash3(x, y, z):
    h = (imul(x, 374761393) + imul(y, 668265263) + imul(z, 1440662683)) & M32
    h = imul(h ^ (h >> 13), 1274126177)
    h ^= h >> 16
    return h / 4294967296.0


def noise3(x, y, z):
    xi, yi, zi = math.floor(x), math.floor(y), math.floor(z)
    xf, yf, zf = x - xi, y - yi, z - zi
    u = xf * xf * (3 - 2 * xf)
    v = yf * yf * (3 - 2 * yf)
    w = zf * zf * (3 - 2 * zf)
    a = hash3(xi, yi, zi)
    b = hash3(xi + 1, yi, zi)
    c = hash3(xi, yi + 1, zi)
    d = hash3(xi + 1, yi + 1, zi)
    e = hash3(xi, yi, zi + 1)
    f = hash3(xi + 1, yi, zi + 1)
    g = hash3(xi, yi + 1, zi + 1)
    h = hash3(xi + 1, yi + 1, zi + 1)
    x1 = a + (b - a) * u
    x2 = c + (d - c) * u
    x3 = e + (f - e) * u
    x4 = g + (h - g) * u
    y1 = x1 + (x2 - x1) * v
    y2 = x3 + (x4 - x3) * v
    return y1 + (y2 - y1) * w


def fbm(x, y, z):
    return (0.5 * noise3(x, y, z) + 0.3 * noise3(x * 2.03 + 11.1, y * 2.03, z * 2.03)
            + 0.2 * noise3(x * 4.1, y * 4.1 + 7.7, z * 4.1))


def smooth(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3 - 2 * t)


# ---------------------------------------------------------------------------
# The path (s = metres along, u = metres right of centre, y = world height)
# ---------------------------------------------------------------------------
S0, S1 = -12, 180


def path_x(s):
    return 2.6 * math.sin(s * 0.045) + 1.2 * math.sin(s * 0.113 + 1.7)


def path_dx(s):
    return 0.117 * math.cos(s * 0.045) + 0.1356 * math.cos(s * 0.113 + 1.7)


def path_y(s):
    return 0.35 * math.sin(s * 0.061 + 0.4) + 0.18 * math.sin(s * 0.17)


def ground_h(s, u):
    a = abs(u)
    return (path_y(s)
            - 0.035 * math.exp(-(((a - 0.55) / 0.16) ** 2))
            + 0.22 * smooth(1.3, 3.0, a) + 0.018 * max(0.0, a - 3)
            + 0.5 * (noise3(s * 0.12, u * 0.12, 3.7) - 0.5) * smooth(1.6, 4.5, a))


def to_world(s, u, y):
    dx = path_dx(s)
    il = 1 / math.sqrt(1 + dx * dx)
    return [path_x(s) + il * u, y, -s + dx * il * u]


def norm(v):
    l = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
    return [v[0] / l, v[1] / l, v[2] / l]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def bez(tb, t):
    a, b, c = (1 - t) * (1 - t), 2 * (1 - t) * t, t * t
    B, M, E = tb["B"], tb["M"], tb["E"]
    return [a * B[0] + b * M[0] + c * E[0], a * B[1] + b * M[1] + c * E[1], a * B[2] + b * M[2] + c * E[2]]


def make_blob(L, c, R, squash, light, green, bush):
    nsub = 8 + math.floor(L() * 12)
    subs = []
    for _ in range(nsub):
        th = L() * TAU
        ph = math.acos(2 * L() - 1)
        rr = R * 0.62 * math.sqrt(L())
        subs.append([c[0] + math.sin(ph) * math.cos(th) * rr, c[1] + math.cos(ph) * rr * squash,
                     c[2] + math.sin(ph) * math.sin(th) * rr, R * (0.22 + L() * 0.22)])
    return {"subs": subs, "light": light, "green": green, "bush": bush, "seed": L() * 100}


def build_layout():
    """Trees (trunk + two levels of branches), foliage clumps, bushes, understory.
    Consumes the layout RNG in exactly the same order as the web version."""
    L = mulberry32(1337)
    tubes, blobs = [], []
    for side in (-1, 1):
        s = S0 + L() * 2
        while s < S1:
            s += 1.2 + L() * 2.6
            back = L() < 0.3
            u = side * (8 + L() * 9 if back else 2.3 + L() ** 1.4 * 5.5)
            H = 7 + L() * 7 if back else 6 + L() * 8
            r0 = 0.1 + L() * 0.22
            inward = L() * 1.2 if back else 0.8 + L() * 2.4
            dx = path_dx(s)
            il = 1 / math.sqrt(1 + dx * dx)
            rv = [il, 0, dx * il]
            tp = [-side * rv[0], 0, -side * rv[2]]
            light = norm([tp[0], 0.35, tp[2]])
            B = to_world(s, u, ground_h(s, u) - 0.1)
            E = [B[0] + tp[0] * inward + (L() - 0.5) * 1.6, B[1] + H, B[2] + tp[2] * inward + (L() - 0.5) * 1.6]
            Mc = [B[0] + tp[0] * inward * 0.2 + (L() - 0.5) * 1.0, B[1] + H * 0.5,
                  B[2] + tp[2] * inward * 0.2 + (L() - 0.5) * 1.0]
            trunk = {"B": B, "M": Mc, "E": E, "r0": r0, "r1": r0 * 0.35, "light": light, "flare": 1}
            tubes.append(trunk)
            green = L()
            nb = 3 + math.floor(L() * 5)
            for _ in range(nb):
                t0 = 0.4 + L() * 0.55
                O = bez(trunk, t0)
                ang = L() * TAU
                d = norm([math.cos(ang) * 0.8 + tp[0] * 0.6, 0.5 + L() * 0.8, math.sin(ang) * 0.8 + tp[2] * 0.6])
                ln = (1.2 + L() * 3.2) * (H / 10)
                sag = L() * 0.25
                rb = (r0 * (1 - 0.65 * t0)) * 0.55
                br = {"B": O,
                      "M": [O[0] + d[0] * ln * 0.5 + (L() - 0.5) * 0.5, O[1] + d[1] * ln * 0.5 + (L() - 0.5) * 0.5,
                            O[2] + d[2] * ln * 0.5 + (L() - 0.5) * 0.5],
                      "E": [O[0] + d[0] * ln, O[1] + d[1] * ln - sag * ln, O[2] + d[2] * ln],
                      "r0": rb, "r1": rb * 0.3, "light": light, "flare": 0}
                tubes.append(br)
                nsub = 1 + math.floor(L() * 3)
                for _ in range(nsub):
                    t1 = 0.4 + L() * 0.5
                    O2 = bez(br, t1)
                    d2 = norm([d[0] + (L() - 0.5) * 1.8, d[1] + 0.3 + (L() - 0.5) * 0.6, d[2] + (L() - 0.5) * 1.8])
                    l2 = ln * (0.3 + L() * 0.35)
                    rs = rb * 0.45
                    sb = {"B": O2,
                          "M": [O2[0] + d2[0] * l2 * 0.5, O2[1] + d2[1] * l2 * 0.5 + 0.1, O2[2] + d2[2] * l2 * 0.5],
                          "E": [O2[0] + d2[0] * l2, O2[1] + d2[1] * l2, O2[2] + d2[2] * l2],
                          "r0": rs, "r1": rs * 0.4, "light": light, "flare": 0}
                    tubes.append(sb)
                    if L() < 0.8:
                        blobs.append(make_blob(L, sb["E"], 0.6 + L() * 1.2, 0.72, light, green, 0))
                if L() < 0.65:
                    blobs.append(make_blob(L, br["E"], 0.8 + L() * 1.3, 0.72, light, green, 0))
            ntop = 1 + math.floor(L() * 2)
            for _ in range(ntop):
                c = bez(trunk, 0.85 + L() * 0.15)
                c[0] += (L() - 0.5) * 1.5
                c[1] += L() * 0.8
                c[2] += (L() - 0.5) * 1.5
                blobs.append(make_blob(L, c, 1.0 + L() * 1.4, 0.7, light, green, 0))
        # bushes along the verge
        s = S0 + L()
        while s < S1:
            s += 0.9 + L() * 2.2
            u = side * (1.75 + L() ** 1.5 * 4.5)
            R = 0.35 + L() * 0.9
            dx = path_dx(s)
            il = 1 / math.sqrt(1 + dx * dx)
            light = norm([-side * il, 0.25, -side * dx * il])
            c = to_world(s, u, ground_h(s, u) + R * 0.45)
            blobs.append(make_blob(L, c, R, 0.62, light, L() * 0.6, 1))
        # understory: leafy walls that close the corridor into a tunnel
        s = S0 + L()
        while s < S1:
            s += 0.6 + L() * 1.3
            u = side * (1.9 + L() * 2.4)
            R = 0.8 + L() * 1.3
            dx = path_dx(s)
            il = 1 / math.sqrt(1 + dx * dx)
            light = norm([-side * il, -0.1, -side * dx * il])
            c = to_world(s, u, ground_h(s, u) + 0.6 + L() * 5.0)
            blobs.append(make_blob(L, c, R, 0.8, light, 0.3 + L() * 0.7, 0))
    return tubes, blobs


# ---------------------------------------------------------------------------
# Scatter: a sparse sampling of the same layout. Points are binned per metre of
# track so a frame only touches what can be in view.
# ---------------------------------------------------------------------------
# point kinds
K_SCAN, K_DUST = 0, 1


class Cloud:
    def __init__(self):
        self.bins = {}
        self.stars = []
        self.rays = {}
        self.count = 0

    def add(self, x, y, z, lum, r, g, b, kind):
        key = int(math.floor(-z))
        self.bins.setdefault(key, []).append((x, y, z, lum, (r, g, b), kind))
        self.count += 1


def scatter(D):
    R = mulberry32(9001)
    tubes, blobs = build_layout()
    cl = Cloud()
    span = S1 - S0

    def count(x):
        return int(x + R())  # stochastic rounding keeps sparse layers unbiased

    # 1. the track: bright, sunlit patches
    for _ in range(count(D * span * 800 * 6)):
        s = S0 + R() * span
        u = (R() * 2 - 1) * 1.55
        a = min(1.0, abs(u) / 1.55)
        tex = fbm(s * 1.3, u * 1.3, 1.1)
        patch = smooth(0.42, 0.68, fbm(s * 0.06, u * 0.25, 5.3))
        b = (0.16 + 0.2 * (1 - a * a)) * (0.5 + 0.9 * tex) * (0.5 + 1.2 * patch)
        w = to_world(s, u, ground_h(s, u))
        cl.add(w[0], w[1], w[2], b, 0.95, 0.96, 0.93, K_SCAN)
    # 2. grass on the verges
    for _ in range(count(D * span * 150 * 5 * 1.5)):
        s = S0 + R() * span
        side = -1 if R() < 0.5 else 1
        u = side * (1.35 + R() ** 1.6 * 2.2)
        y = ground_h(s, u) + R() * R() * 0.4
        g = 0.09 + 0.16 * (1 - smooth(1.35, 3.5, abs(u))) + R() * 0.05
        w = to_world(s, u, y)
        cl.add(w[0], w[1], w[2], g, 0.66, 0.76, 0.58, K_SCAN)
    # 3. forest floor
    for _ in range(count(D * span * 900 * 2.5)):
        s = S0 + R() * span
        side = -1 if R() < 0.5 else 1
        u = side * (1.9 + 19 * R() ** 1.7)
        tex = fbm(s * 0.9, u * 0.9, 9.2)
        b = (0.05 + 0.13 * tex) * (1.2 - 0.6 * smooth(3, 20, abs(u)))
        w = to_world(s, u, ground_h(s, u))
        cl.add(w[0], w[1], w[2], b, 0.8, 0.79, 0.74, K_SCAN)
    # 4. trunks and branches
    for tb in tubes:
        B, Mc, E = tb["B"], tb["M"], tb["E"]
        ln = math.dist(B, E)
        area = math.pi * (tb["r0"] + tb["r1"]) * ln
        n = count(max(D * ln * 22, D * area * 150))
        for _ in range(n):
            t = R()
            th = R() * TAU
            c = bez(tb, t)
            a1, a2 = 2 * (1 - t), 2 * t
            T = norm([a1 * (Mc[i] - B[i]) + a2 * (E[i] - Mc[i]) for i in range(3)])
            e1 = norm(cross(T, [1, 0, 0]) if abs(T[1]) > 0.9 else cross(T, [0, 1, 0]))
            e2 = cross(T, e1)
            ct, st = math.cos(th), math.sin(th)
            nx, ny, nz = (ct * e1[i] + st * e2[i] for i in range(3))
            groove = noise3(ct * 1.6 + c[0], st * 1.6, t * ln * 0.7)
            r = (tb["r0"] + (tb["r1"] - tb["r0"]) * t) * (0.82 + 0.36 * groove)
            if tb["flare"]:
                r *= 1 + 0.7 * math.exp(-t * ln * 1.6)
            li = tb["light"]
            lam = max(0.0, nx * li[0] + ny * li[1] + nz * li[2])
            b = (0.06 + 0.4 * lam * lam + 0.05 * R()) * (0.75 + 0.5 * groove)
            cl.add(c[0] + nx * r, c[1] + ny * r, c[2] + nz * r, b, 0.86, 0.86, 0.82, K_SCAN)
    # 5. foliage and bushes
    for bl in blobs:
        li = bl["light"]
        for sb in bl["subs"]:
            rs = sb[3]
            n = count(D * rs * rs * (460 if bl["bush"] else 420) * 0.6)
            for _ in range(n):
                th = R() * TAU
                cz = 2 * R() - 1
                sz = math.sqrt(1 - cz * cz)
                nx, ny, nz = sz * math.cos(th), cz, sz * math.sin(th)
                nn = fbm(nx * 1.7 + bl["seed"], ny * 1.7 + sb[0] * 0.3, nz * 1.7 + sb[2] * 0.3)
                r = rs * (0.9 + 0.1 * R()) * (0.7 + 0.6 * nn)
                px, py, pz = sb[0] + nx * r, sb[1] + ny * r * 0.85, sb[2] + nz * r
                leaf = noise3(px * 2.8, py * 2.8, pz * 2.8)
                if leaf < 0.38:
                    continue
                lam = max(0.0, nx * li[0] + ny * li[1] + nz * li[2])
                b = (0.12 + 0.75 * lam + 0.2 * max(0.0, ny)) * (0.35 + 0.9 * leaf)
                if bl["bush"]:
                    b *= 0.8
                g = min(1.0, max(0.0, 0.25 + 0.45 * bl["green"] + 0.3 * ny + 0.5 * (nn - 0.5)))
                cl.add(px, py, pz, b, 0.74 - 0.28 * g, 0.76 - 0.06 * g, 0.72 - 0.34 * g, K_SCAN)
    # 6. dust motes
    for _ in range(count(span * 40 * 0.25)):
        s = S0 + R() * span
        u = (R() * 2 - 1) * 16
        big = R() < 0.03
        y = ground_h(s, u) + 0.3 + R() ** 1.3 * 16
        b = 0.9 + R() * 0.1 if big else 0.35 + R() * 0.45
        w = to_world(s, u, y)
        cl.add(w[0], w[1], w[2], b, 1.0, 1.0, 0.96, K_DUST)
    # 7. stars (direction only; drawn at infinity)
    for _ in range(260):
        th = R() * TAU
        cy = 0.02 + R() * 0.98
        sy = math.sqrt(1 - cy * cy)
        cl.stars.append((sy * math.cos(th), cy, sy * math.sin(th), 0.3 + R() ** 3 * 0.7))
    # 8. ground scan rays: line segments laid along the track, drawn as lines
    for _ in range(count(span * 52 * 0.3)):
        s = S0 + R() * span
        u = (R() * 2 - 1) * (2.2 if R() < 0.45 else 26)
        ln = 0.5 + R() * R() * 5
        b = 0.18 + 0.45 * R()
        w0 = to_world(s, u, ground_h(s, u) + 0.01)
        w1 = to_world(s + ln, u, ground_h(s + ln, u) + 0.01)
        cl.rays.setdefault(int(math.floor(-w0[2])), []).append((w0[0], w0[1], w0[2], w1[0], w1[1], w1[2], b))
    return cl


# ---------------------------------------------------------------------------
# Shots (same timeline as the web version)
# ---------------------------------------------------------------------------
CYCLE, WALK, TUNNEL = 22.0, 13.0, 4.5


def shot_at(t):
    k = math.floor(t / CYCLE)
    lt = t - k * CYCLE
    base = 18 + ((k * 41) % 90)
    if lt < WALK:
        s = base + 1.35 * lt
        return dict(name="walk", lt=lt, s=s, u=0.3, h=1.15 + 0.025 * math.sin(lt * 11), ts=s + 10, tu=-3.6,
                    th=-0.2, twist=6.2 * smooth(2.5, 7.5, lt) * (1 - smooth(9.6, 12.7, lt)), cs=30,
                    streak=1.0, glow=1.2, gain=2.4)
    lt -= WALK
    if lt < TUNNEL:
        s = base + 24 + 0.9 * lt
        return dict(name="tunnel", lt=lt, s=s, u=0.0, h=1.35, ts=s + 20, tu=0.0, th=1.1, twist=0.0, cs=30,
                    streak=1.0, glow=2.0, gain=2.4)
    lt -= TUNNEL
    s = base + 33 + 0.7 * lt
    return dict(name="verge", lt=lt, s=s, u=-2.4, h=4.2 + 0.1 * lt, ts=s + 9, tu=2.2, th=0.6, twist=0.0, cs=30,
                streak=0.15, glow=0.0, gain=3.8)


# ---------------------------------------------------------------------------
# Renderer
# ---------------------------------------------------------------------------
RAMP = " .·:•*"
FOV = math.radians(62)
FOG = 40.0
FOG_RAY = 24.0


class Renderer:
    def __init__(self, cloud):
        self.cloud = cloud
        self.last_points = 0

    def frame(self, t, cols, rows, hud=True, fps=None, paused=False):
        """Returns the frame as one string (rows lines, no trailing newline)."""
        sh = shot_at(t)
        cam = to_world(sh["s"], sh["u"], ground_h(sh["s"], sh["u"]) + sh["h"])
        tgt = to_world(sh["ts"], sh["tu"], ground_h(sh["ts"], sh["tu"]) + sh["th"])
        F = norm([tgt[0] - cam[0], tgt[1] - cam[1], tgt[2] - cam[2]])
        Rt = norm(cross(F, [0, 1, 0]))
        U = cross(Rt, F)
        f0, f1, f2 = F
        r0, r1, r2 = Rt
        u0, u1, u2 = U
        cx_, cy_, cz_ = cam

        # vortex axis through the far end of the visible track
        vs = sh["s"] + sh["cs"]
        vp = to_world(vs, 0, ground_h(vs, 0) + 1.0)
        dx, dy, dz = vp[0] - cx_, vp[1] - cy_, vp[2] - cz_
        vd = dx * f0 + dy * f1 + dz * f2
        ccx = (dx * r0 + dy * r1 + dz * r2) / vd
        ccy = (dx * u0 + dy * u1 + dz * u2) / vd

        twist = sh["twist"]
        tn = min(1.0, max(0.0, twist / 6.0))
        glow_k = sh["glow"]
        gain = sh["gain"]
        streak = sh["streak"]
        fy = (rows / 2) / math.tan(FOV / 2)
        fx = fy * 2.0  # terminal cells are about twice as tall as wide
        hw, hh = cols / 2, rows / 2
        n = cols * rows
        acc = [0.0] * n
        zb = [1e9] * n
        tint = [None] * n
        exp = math.exp
        cos, sin, sqrt = math.cos, math.sin, math.sqrt

        s_cam = -cz_
        lo, hi = int(s_cam - 6), int(s_cam + 58)
        bins = self.cloud.bins
        used = 0
        for key in range(lo, hi):
            pts = bins.get(key)
            if not pts:
                continue
            for x, y, z, lum, col, kind in pts:
                dx, dy, dz = x - cx_, y - cy_, z - cz_
                d = dx * f0 + dy * f1 + dz * f2
                if d < 0.3 or d > 70.0:
                    continue
                vx = dx * r0 + dy * r1 + dz * r2
                vy = dx * u0 + dy * u1 + dz * u2
                used += 1
                if kind == K_SCAN:
                    a = exp(-(d / FOG) ** 2) * (0.25 + 0.75 * smooth(0.8, 6.0, d))
                    if glow_k:
                        gx, gy = vx / d - ccx, vy / d - ccy
                        a *= 1.0 + glow_k * exp(-(gx * gx + gy * gy) / 0.012) * smooth(8.0, 22.0, d)
                    a *= gain
                else:
                    a = exp(-(d / 34.0) ** 2) * 1.4
                if twist:
                    qx, qy = vx - ccx * d, vy - ccy * d
                    rn = sqrt(qx * qx + qy * qy) / d
                    w = smooth(2.5, 20.0, d)
                    ang = twist * w * (0.12 + 1.5 * exp(-rn * rn / 0.16))
                    cs, sn = cos(ang), sin(ang)
                    qx, qy = cs * qx - sn * qy, sn * qx + cs * qy
                    k = 1.0 - 0.22 * tn * w
                    eye = 0.1 * tn * smooth(6.0, 18.0, d) * (1.0 - smooth(32.0, 46.0, d))
                    k *= (rn + eye) / max(rn, 1e-4)
                    vx, vy = ccx * d + qx * k, ccy * d + qy * k
                sx = int(hw + vx / d * fx)
                sy = int(hh - vy / d * fy)
                if 0 <= sx < cols and 0 <= sy < rows:
                    i = sy * cols + sx
                    acc[i] += lum * a
                    if d < zb[i]:
                        zb[i] = d
                        tint[i] = col
        # ground rays: project both ends (with the same swirl) and draw a line
        def proj(x, y, z):
            dx, dy, dz = x - cx_, y - cy_, z - cz_
            d = dx * f0 + dy * f1 + dz * f2
            if d < 0.3:
                return None
            vx = dx * r0 + dy * r1 + dz * r2
            vy = dx * u0 + dy * u1 + dz * u2
            if twist:
                qx, qy = vx - ccx * d, vy - ccy * d
                rn = sqrt(qx * qx + qy * qy) / d
                w = smooth(2.5, 20.0, d)
                ang = twist * w * (0.12 + 1.5 * exp(-rn * rn / 0.16))
                cs, sn = cos(ang), sin(ang)
                qx, qy = cs * qx - sn * qy, sn * qx + cs * qy
                k = 1.0 - 0.22 * tn * w
                eye = 0.1 * tn * smooth(6.0, 18.0, d) * (1.0 - smooth(32.0, 46.0, d))
                k *= (rn + eye) / max(rn, 1e-4)
                vx, vy = ccx * d + qx * k, ccy * d + qy * k
            return hw + vx / d * fx, hh - vy / d * fy, d

        if streak > 0.05:
            rays = self.cloud.rays
            white = (0.92, 0.94, 0.92)
            for key in range(lo, min(hi, lo + 44)):
                for x0, y0, z0, x1, y1, z1, b in rays.get(key, ()):
                    p0 = proj(x0, y0, z0)
                    if p0 is None or p0[2] > 50.0:
                        continue
                    p1 = proj(x1, y1, z1)
                    if p1 is None:
                        continue
                    a = b * streak * exp(-(p0[2] / FOG_RAY) ** 2) * 4.0
                    if a < 0.02:
                        continue
                    ddx, ddy = p1[0] - p0[0], p1[1] - p0[1]
                    steps = int(min(80, max(abs(ddx), abs(ddy)))) + 1
                    ix, iy = ddx / steps, ddy / steps
                    px, py = p0[0], p0[1]
                    for j in range(steps):
                        sx, sy = int(px), int(py)
                        if 0 <= sx < cols and 0 <= sy < rows:
                            i = sy * cols + sx
                            acc[i] += a * (1 - 0.6 * j / steps)
                            if tint[i] is None:
                                tint[i] = white
                        px += ix
                        py += iy
                    used += 1

        # stars at infinity
        for x, y, z, b in self.cloud.stars:
            d = x * f0 + y * f1 + z * f2
            if d <= 0.05:
                continue
            sx = int(hw + (x * r0 + y * r1 + z * r2) / d * fx)
            sy = int(hh - (x * u0 + y * u1 + z * u2) / d * fy)
            if 0 <= sx < cols and 0 <= sy < rows:
                i = sy * cols + sx
                if acc[i] < b * 0.6:
                    acc[i] = b * 0.6
                    tint[i] = (1.0, 1.0, 1.0)
        self.last_points = used

        # shade: character from accumulated density, colour from the nearest point
        out = []
        last = None
        nr = len(RAMP) - 1
        for row in range(rows):
            line = []
            base = row * cols
            for c in range(cols):
                v = acc[base + c]
                if v < 0.045:
                    if last is not None:
                        line.append("\x1b[0m")
                        last = None
                    line.append(" ")
                    continue
                lv = 1.0 - exp(-v * 0.32)
                ch = RAMP[min(nr, 1 + int(lv * nr))]
                tr, tg, tb = tint[base + c] or (0.9, 0.9, 0.9)
                k = 60 + 195 * lv
                rgb = (int(tr * k) & 0xF8, int(tg * k) & 0xF8, int(tb * k) & 0xF8)
                if rgb != last:
                    line.append("\x1b[38;2;%d;%d;%dm" % rgb)
                    last = rgb
                line.append(ch)
            out.append("".join(line))
        if hud and rows > 2:
            fps_s = "" if fps is None else "  %4.1f fps" % fps
            text = " POINTCLOUD WALK  %s  t %5.1fs  twist %4.2f%s  %d pts%s " % (
                sh["name"].upper(), t, twist, fps_s, used, "  [paused]" if paused else "")
            keys = " space pause · r restart · q quit "
            out[0] = "\x1b[0m\x1b[38;2;200;206;196m" + text[:cols].ljust(cols) + "\x1b[0m"
            out[-1] ="\x1b[0m\x1b[38;2;120;126;118m" + keys[:cols].ljust(cols) + "\x1b[0m"
        return "\n".join(out) + "\x1b[0m", sh


# ---------------------------------------------------------------------------
# Terminal plumbing
# ---------------------------------------------------------------------------
def term_size(default_cols=120, default_rows=40):
    sz = shutil.get_terminal_size((default_cols, default_rows))
    return max(20, sz.columns), max(8, sz.lines)


def run_interactive(renderer):
    import termios
    import tty

    if not sys.stdin.isatty() or not sys.stdout.isatty():
        sys.stderr.write("interactive mode needs a terminal; use --at T for a snapshot\n")
        return 2
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    out = sys.stdout
    stop = {"flag": False}

    def on_signal(_sig, _frm):
        stop["flag"] = True

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGHUP, on_signal)
    try:
        tty.setcbreak(fd)
        out.write("\x1b[?1049h\x1b[?25l\x1b[2J")
        out.flush()
        t = 0.0
        paused = False
        fps = None
        win_start, win_frames = time.perf_counter(), 0
        last = time.perf_counter()
        while not stop["flag"]:
            now = time.perf_counter()
            dt = min(0.1, now - last)
            last = now
            win_frames += 1
            if now - win_start >= 1.0:  # frames counted over the last second
                fps = win_frames / (now - win_start)
                win_start, win_frames = now, 0
            if not paused:
                t += dt
            while select.select([sys.stdin], [], [], 0)[0]:
                ch = os.read(fd, 1)
                if ch in (b"q", b"Q", b"\x03"):
                    stop["flag"] = True
                elif ch == b" ":
                    paused = not paused
                elif ch in (b"r", b"R"):
                    t = 0.0
            if stop["flag"]:
                break
            cols, rows = term_size()
            frame, _ = renderer.frame(t, cols, rows, fps=fps, paused=paused)
            out.write("\x1b[H" + frame)
            out.flush()
            spare = 1 / 30 - (time.perf_counter() - now)
            if spare > 0:
                time.sleep(spare)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        out.write("\x1b[0m\x1b[?25h\x1b[?1049l")
        out.flush()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="point-cloud forest walk in the terminal")
    ap.add_argument("--at", type=float, help="print a single frame at time T (seconds) and exit")
    ap.add_argument("--cols", type=int, help="grid width (default: terminal width)")
    ap.add_argument("--rows", type=int, help="grid height (default: terminal height)")
    ap.add_argument("--bench", type=int, metavar="N", help="time N frames across one cycle, print stats, exit")
    ap.add_argument("--density", type=float, default=0.016, help="points per layout unit (default 0.016)")
    args = ap.parse_args(argv)

    t0 = time.perf_counter()
    cloud = scatter(args.density)
    gen_s = time.perf_counter() - t0
    renderer = Renderer(cloud)

    if args.bench:
        cols, rows = args.cols or 120, args.rows or 40
        times, used = [], []
        for i in range(args.bench):
            t = CYCLE * i / args.bench
            a = time.perf_counter()
            renderer.frame(t, cols, rows)
            times.append(time.perf_counter() - a)
            used.append(renderer.last_points)
        times.sort()
        avg = sum(times) / len(times)
        print("grid %dx%d  cloud %d pts (built in %.2fs)  frames %d" % (cols, rows, cloud.count, gen_s, len(times)))
        print("per frame: avg %.1f ms  median %.1f ms  p95 %.1f ms  max %.1f ms  -> %.1f fps avg, %.1f fps p95" % (
            avg * 1e3, times[len(times) // 2] * 1e3, times[int(len(times) * 0.95) - 1] * 1e3, times[-1] * 1e3,
            1 / avg, 1 / times[int(len(times) * 0.95) - 1]))
        print("points projected per frame: avg %d  max %d" % (sum(used) / len(used), max(used)))
        return 0
    if args.at is not None:
        tc, tr = term_size()
        cols, rows = args.cols or tc, args.rows or tr
        frame, sh = renderer.frame(args.at, cols, rows)
        sys.stdout.write(frame + "\n")
        return 0
    return run_interactive(renderer)


if __name__ == "__main__":
    sys.exit(main())
