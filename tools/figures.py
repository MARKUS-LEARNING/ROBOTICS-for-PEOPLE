#!/usr/bin/env python3
"""Draw the textbook's figures. Every curve is computed from the equation it shows.

  python3 tools/figures.py            rewrite the figures
  python3 tools/figures.py --check    fail if a committed figure differs from what this script draws

Plain SVG, standard library only. Animated figures use CSS inside the SVG, so they play wherever images are shown. Each one
also gets a still copy, NAME.still.svg. The website serves it to readers who ask their device for reduced motion
(browsers ignore that setting inside an embedded SVG, so tools/sitebuild.py switches the file instead).
"""
from __future__ import annotations

import math, os, re, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INK, GREY, GRID = '#0f172a', '#475569', '#cbd5e1'
BLUE, RED, GREEN, SOFT = '#1d4ed8', '#c2410c', '#15803d', '#dbeafe'
L1, L2 = 0.4, 0.3                                        # the two-link arm used throughout the notes
LA = '02_Mathematics_for_Robotics/01_Linear_Algebra/'
CA = '02_Mathematics_for_Robotics/02_Calculus/'
PR = '02_Mathematics_for_Robotics/03_Probability_and_Statistics/'
RO = '02_Mathematics_for_Robotics/04_Spatial_Math/'
HT = '03_Kinematics_and_Dynamics/01_Forward_and_Inverse_Kinematics/01_Fundamentals_and_Structure/'
FK = '03_Kinematics_and_Dynamics/01_Forward_and_Inverse_Kinematics/02_Position_Analysis/01_Forward_Kinematics/'
TQ = '03_Kinematics_and_Dynamics/02_Dynamics_of_Robot_Manipulators/02_Formulations_and_Calculation/'


def n(x) -> str:
    s = f'{x:.1f}'
    return '0' if s in ('0.0', '-0.0') else s.removesuffix('.0')


class Fig:
    def __init__(self, w, h, alt):
        self.w, self.h, self.alt, self.o, self.css = w, h, alt, [], []

    def add(self, s): self.o.append(s)

    def line(self, x1, y1, x2, y2, c=GREY, w=2, dash='', arrow=False, both=False):
        a = f' stroke-dasharray="{dash}"' if dash else ''
        if arrow or both:
            a += f' marker-end="url(#a{c[1:]})"'
        if both:
            a += f' marker-start="url(#a{c[1:]})"'
        self.add(f'<line x1="{n(x1)}" y1="{n(y1)}" x2="{n(x2)}" y2="{n(y2)}" stroke="{c}" stroke-width="{w}"{a}/>')

    def path(self, pts, c=BLUE, w=3, fill='none', close=False, dash='', extra=''):
        d = 'M' + ' L'.join(f'{n(x)} {n(y)}' for x, y in pts) + ('Z' if close else '')
        a = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<path d="{d}" fill="{fill}" stroke="{c}" stroke-width="{w}" stroke-linejoin="round" stroke-linecap="round"{a}{extra}/>')

    def dot(self, x, y, r=6, c=INK, fill=None, w=3, cls=''):
        k = f' class="{cls}"' if cls else ''
        self.add(f'<circle cx="{n(x)}" cy="{n(y)}" r="{r}" fill="{fill or c}" stroke="{c}" stroke-width="{w}"{k}/>')

    def rect(self, x, y, w, h, c=SOFT, stroke='none', r=0):
        self.add(f'<rect x="{n(x)}" y="{n(y)}" width="{n(w)}" height="{n(h)}" rx="{r}" fill="{c}" stroke="{stroke}" stroke-width="1.5"/>')

    def text(self, x, y, s, c=INK, at='start', size=16, bold=False):
        s = s.replace('&', '&amp;').replace('<', '&lt;'); size = round(size*1.25)      # readable at phone width
        k = f'x="{n(x)}" y="{n(y)}" text-anchor="{at}" font-size="{size}"' + (' font-weight="bold"' if bold else '')
        self.add(f'<text {k} fill="#fff" stroke="#fff" stroke-width="5" stroke-linejoin="round" aria-hidden="true">{s}</text><text {k} fill="{c}">{s}</text>')

    def arm(self, x, y, q1, q2, S, c1='#1e3a8a', c2='#3b82f6', wall=False, w=14):
        ex, ey = x + S*L1*math.cos(q1), y - S*L1*math.sin(q1)
        hx, hy = ex + S*L2*math.cos(q1 + q2), ey - S*L2*math.sin(q1 + q2)
        if wall:
            self.rect(x - 34, y - 40, 20, 80, GRID)
        for p, q, c, k in (((x, y), (ex, ey), c1, w), ((ex, ey), (hx, hy), c2, w - 3)):
            self.add(f'<line x1="{n(p[0])}" y1="{n(p[1])}" x2="{n(q[0])}" y2="{n(q[1])}" stroke="{c}" stroke-width="{k}" stroke-linecap="round"/>')
        for p in ((x, y), (ex, ey)):
            self.dot(*p, r=w*0.62, fill='#fff')
        return (ex, ey), (hx, hy)

    def animate(self, name, frames, seconds, inner, still=0):
        """Wrap `inner` in a group whose CSS transform steps through `frames`; `still` is the frame shown without motion."""
        k = len(frames) - 1
        self.css.append(f'@keyframes {name}{{' + ''.join(f'{100*i/k:.4g}%{{transform:{f}}}' for i, f in enumerate(frames)) + '}'
                        f'.{name}{{transform:{frames[still]};animation:{name} {seconds}s linear infinite}}')
        self.add(f'<g class="{name}">'); inner(); self.add('</g>')

    def plot(self, x, y, w, h, xr, yr, xlabel='', ylabel='', xticks=(), yticks=()):
        fx = lambda v: x + w*(v - xr[0])/(xr[1] - xr[0]); fy = lambda v: y + h - h*(v - yr[0])/(yr[1] - yr[0])
        for v, s in xticks:
            self.line(fx(v), y, fx(v), y + h, GRID, 1); self.text(fx(v), y + h + 22, s, GREY, 'middle', 14)
        for v, s in yticks:
            self.line(x, fy(v), x + w, fy(v), GRID, 1); self.text(x - 8, fy(v) + 5, s, GREY, 'end', 14)
        self.line(x, y, x, y + h, GREY, 1.5); self.line(x, y + h, x + w, y + h, GREY, 1.5)
        if xlabel: self.text(x + w, y + h + 44, xlabel, GREY, 'end', 14)
        if ylabel: self.text(x, y - 10, ylabel, INK, 'start', 14)
        return fx, fy

    def svg(self, still=False) -> str:
        body = '\n'.join(self.o); used = [c for c in (INK, GREY, BLUE, RED, GREEN) if f'#a{c[1:]})' in body]
        marks = ''.join(f'<marker id="a{c[1:]}" markerUnits="userSpaceOnUse" markerWidth="15" markerHeight="15" viewBox="0 0 8 8" refX="7" refY="4" '
                        f'orient="auto-start-reverse"><path d="M0 0L8 4L0 8z" fill="{c}"/></marker>' for c in used)
        css = '<style>' + ''.join(self.css) + '</style>' if self.css else ''
        if still:
            css = re.sub(r'animation:[^}]*', '', re.sub(r'@keyframes \w+\{(?:[^{}]*\{[^{}]*\})*\}', '', css))
        return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.w} {self.h}" font-family="Helvetica, Arial, sans-serif" role="img" '
                f'aria-label="{self.alt}">\n{css}<defs>{marks}</defs>\n<rect width="{self.w}" height="{self.h}" fill="#fff"/>\n{body}\n</svg>\n')


# ------------------------------------------------------------------------------------------------------- linear algebra
def grid_lines(f, m, c=GRID, cols=3, rows=2):
    for i in range(cols + 1): f.path([m(i, 0), m(i, rows)], c, 1.5)
    for j in range(rows + 1): f.path([m(0, j), m(cols, j)], c, 1.5)


def matrix_moves():
    f = Fig(660, 300, 'A square grid before and after a matrix. The right arrow lands at (1, 1), the up arrow at (-1, 1), and the point (2, 1) at (1, 3).')
    for ox, A, labels, title, tx in ((70, (1, 0, 0, 1), ('right', 'up', '(2, 1)'), 'Before', 136), (470, (1, -1, 1, 1), ('(1, 1)', '(-1, 1)', '(1, 3)'), 'After', 400)):
        m = lambda x, y: (ox + 44*(A[0]*x + A[1]*y), 250 - 44*(A[2]*x + A[3]*y))
        grid_lines(f, m); o, r, u, r2, p = m(0, 0), m(1, 0), m(0, 1), m(2, 0), m(2, 1)
        f.line(*o, *r2, BLUE, 2, '6 5'); f.line(*r2, *p, RED, 2, '6 5'); f.line(*o, *r, BLUE, 5, arrow=True); f.line(*o, *u, RED, 5, arrow=True); f.dot(*p)
        f.text(tx, 40, title, at='middle'); f.text(p[0] + 12, p[1] - 10, labels[2])
        f.text(r[0] + (-8 if ox == 70 else 14), r[1] + (26 if ox == 70 else 10), labels[0], BLUE, 'middle' if ox == 70 else 'start'); f.text(u[0] - 12, u[1] + 5, labels[1], RED, 'end')
    f.line(262, 180, 350, 180, GREY, 3, arrow=True); f.text(304, 166, 'matrix', GREY, 'middle')
    return f


def matrix_animated():
    f = Fig(560, 330, 'Animation: a square grid with a small house on it turns and grows as the matrix is applied, then returns. Lines stay straight and the origin stays still.')
    S, ox, oy, N = 46, 270, 280, 60; frames = []
    for i in range(N + 1):
        t = i/N; u = min(1, max(0, 2.6*t - 0.3)) if t < .5 else min(1, max(0, 2.3 - 2.6*t)); u = u*u*(3 - 2*u)
        # straight-line blend from the identity to [[1,-1],[1,1]]; the SVG y axis points down
        frames.append(f'matrix(1,{-u:.4f},{u:.4f},1,{ox},{oy})')
    m = lambda x, y: (S*x, -S*y)
    def inner():
        grid_lines(f, m, '#94a3b8', 3, 3); f.path([m(1, 1), m(2, 1), m(2, 1.7), m(1.5, 2.2), m(1, 1.7)], INK, 2.5, SOFT, True)
        f.line(0, 0, *m(1, 0), BLUE, 5, arrow=True); f.line(0, 0, *m(0, 1), RED, 5, arrow=True)
    f.animate('m', frames, 7, inner, still=30)
    f.dot(ox, oy, 5); f.text(ox, oy + 30, 'origin: never moves', GREY, 'middle', 14); f.text(20, 32, 'Watch the two arrows. The whole grid follows them.')
    return f


def order_matters():
    f = Fig(660, 260, 'Turn left then walk three steps ends three steps up. Walk three steps then turn left ends three steps right.')
    for ox, title in ((40, 'Turn left, then walk'), (370, 'Walk, then turn left')):
        f.text(ox, 30, title, bold=True); x, y = ox + 40, 225
        for k in range(5): f.line(x + 45*k, y - 180, x + 45*k, y, GRID, 1); f.line(x, y - 45*k, x + 180, y - 45*k, GRID, 1)
        e = (x, y - 135) if ox == 40 else (x + 135, y)
        f.line(x, y, *e, BLUE, 4, '8 6'); f.dot(x, y, 6, GREY); f.dot(*e, 7, RED)
        f.line(e[0], e[1], e[0], e[1] - 40, RED, 4, arrow=True); f.text(e[0] + 14, e[1] + (6 if ox == 40 else -12), 'you', RED); f.text(x + 10, y + 22, 'start', GREY, size=14)
    return f


def squash():
    f = Fig(660, 280, 'A matrix sends right to (1, 2) and up to (2, 4). The whole grid collapses onto one line, and two different points land on the same spot.')
    m = lambda x, y: (60 + 42*x, 230 - 42*y); grid_lines(f, m, cols=4, rows=3)
    f.line(*m(0, 0), *m(1, 0), BLUE, 5, arrow=True); f.line(*m(0, 0), *m(0, 1), RED, 5, arrow=True)
    f.dot(*m(2, 1), 7, GREEN); f.text(m(2, 1)[0] + 12, m(2, 1)[1] - 8, '(2, 1)', GREEN); f.dot(*m(0, 2), 7, GREEN); f.text(m(0, 2)[0] + 12, m(0, 2)[1] - 8, '(0, 2)', GREEN)
    f.line(270, 150, 370, 150, GREY, 3, arrow=True); f.text(318, 136, 'squash', GREY, 'middle')
    k = lambda x, y: (400 + 22*(x + 2*y), 250 - 22*(2*x + 4*y)); f.path([k(0, 0), k(1, 2)], GRID, 10)
    f.line(*k(0, 0), *k(0, 1), RED, 5, arrow=True); f.line(*k(0, 0), *k(1, 0), BLUE, 5, arrow=True); f.dot(*k(2, 1), 8, GREEN)
    f.text(k(2, 1)[0] + 16, k(2, 1)[1] + 4, 'both land here', GREEN, size=15); f.text(k(1, 0)[0] + 14, k(1, 0)[1] + 8, 'right', BLUE, size=15); f.text(k(0, 1)[0] + 14, k(0, 1)[1] + 14, 'up', RED, size=15)
    return f


def frames_fig():
    f = Fig(620, 340, 'The robot base frame, a camera at (0.5, 0.2) turned 90 degrees, and a cup the camera sees at (0.3, 0.1). In the base frame the cup is at (0.4, 0.5).')
    S = 480; m = lambda x, y: (90 + S*x, 295 - S*y); b, c, p = m(0, 0), m(.5, .2), m(.4, .5)
    f.line(*b, *m(.18, 0), INK, 4, arrow=True); f.line(*b, *m(0, .18), INK, 4, arrow=True); f.text(b[0] - 10, b[1] + 26, 'robot base'); f.text(m(.18, 0)[0] + 8, b[1] + 6, 'x'); f.text(b[0] - 6, m(0, .18)[1] - 8, 'y', at='end')
    f.line(*c, *m(.5, .35), RED, 4, arrow=True); f.line(*c, *m(.35, .2), RED, 4, arrow=True); f.text(m(.5, .35)[0] + 10, m(.5, .35)[1] + 8, 'camera x', RED); f.text(m(.35, .2)[0] - 8, c[1] + 6, 'camera y', RED, 'end'); f.text(c[0] + 14, c[1] + 6, 'camera', RED, bold=True)
    f.line(*b, *c, GREY, 2, '6 5', arrow=True); f.text(m(.3, .09)[0] + 6, m(.3, .09)[1] + 14, 't = (0.5, 0.2)', GREY, size=15)
    f.line(*c, *p, RED, 2, '6 5', arrow=True); f.line(*b, *p, BLUE, 2.5, '6 5', arrow=True)
    f.dot(*p, 8, GREEN); f.text(p[0] - 14, p[1] - 16, 'cup', GREEN, bold=True); f.text(p[0] + 34, p[1] + 2, 'camera says (0.3, 0.1)', RED, size=15); f.text(100, m(0, .47)[1], 'base says (0.4, 0.5)', BLUE, size=15)
    return f


def svd2(a, b, c, d):
    """2x2 SVD: angles of V and U and the two singular values, for [[a,b],[c,d]] with positive determinant."""
    e, g, h, k = (a + d)/2, (a - d)/2, (c + b)/2, (c - b)/2
    q, r = math.hypot(e, k), math.hypot(g, h); a1, a2 = math.atan2(h, g), math.atan2(k, e)
    return (a2 - a1)/2, (a2 + a1)/2, q + r, q - r         # angle of V^T, angle of U, s1, s2


def svd_steps():
    A = (1.2, 0.8, 0.1, 0.9); tv, tu, s1, s2 = svd2(*A)
    f = Fig(760, 250, 'A circle and two marked directions: first turned, then stretched into an ellipse along the axes, then turned again.')
    rot = lambda t, p: (math.cos(t)*p[0] - math.sin(t)*p[1], math.sin(t)*p[0] + math.cos(t)*p[1])
    circ = [(math.cos(2*math.pi*i/72), math.sin(2*math.pi*i/72)) for i in range(72)]; v1, v2 = rot(-tv, (1, 0)), rot(-tv, (0, 1))
    steps = [lambda p: p, lambda p: rot(tv, p), lambda p: (s1*rot(tv, p)[0], s2*rot(tv, p)[1]), lambda p: rot(tu, (s1*rot(tv, p)[0], s2*rot(tv, p)[1]))]
    for i, (g, s) in enumerate(zip(steps, ('start', '1. turn', '2. stretch', '3. turn'))):
        ox, oy, S = 95 + 190*i, 140, 50; m = lambda p: (ox + S*p[0], oy - S*p[1])
        f.line(ox - 84, oy, ox + 84, oy, GRID, 1); f.line(ox, oy - 80, ox, oy + 80, GRID, 1); f.path([m(g(p)) for p in circ], GREY, 2.5, '#f1f5f9', True)
        f.line(ox, oy, *m(g(v1)), BLUE, 4, arrow=True); f.line(ox, oy, *m(g(v2)), RED, 4, arrow=True); f.text(ox, 35, s, at='middle', bold=True)
    f.text(475, 238, 'stretch amounts = singular values', GREY, 'middle', 14)
    return f


def damping():
    f = Fig(660, 330, 'Joint speed needed per unit of hand speed against singular value. The exact answer shoots up near zero. The damped answer peaks at ten and falls to zero.')
    mu = .05; fx, fy = f.plot(70, 50, 540, 220, (0, .4), (0, 40), 'singular value: how easily the arm moves this way', 'joint speed per unit of hand speed', [(v/10, f'{v/10:g}') for v in range(5)], [(v, str(v)) for v in (0, 10, 20, 30, 40)])
    f.path([(fx(.025 + .375*i/150), fy(1/(.025 + .375*i/150))) for i in range(151)], RED); f.path([(fx(.4*i/200), fy((.4*i/200)/((.4*i/200)**2 + mu*mu))) for i in range(201)], BLUE)
    f.text(fx(.045), fy(31), 'exact: 1/σ, no limit', RED); f.text(fx(.085), fy(13), 'damped (μ = 0.05): never above 10', BLUE); f.dot(fx(mu), fy(10), 5, BLUE)
    return f


# --------------------------------------------------------------------------------------------------------------- torque
def near_far():
    f = Fig(700, 330, 'The same 1 kilogram bottle held 0.2 metres from the shoulder needs 2 newton-metres. Held at 0.6 metres it needs 5.9.')
    for y, d, t in ((95, .2, '2.0 N·m'), (250, .6, '5.9 N·m')):
        x0, x1 = 110, 110 + 560*d
        f.dot(60, y - 34, 17, INK, '#fff'); f.line(60, y - 16, 60, y + 42, INK, 5); f.line(60, y, x0 - 8, y, INK, 5); f.line(x0, y, x1, y, '#1e3a8a', 11); f.dot(x0, y, 8, INK, '#fff')
        f.rect(x1 - 9, y - 46, 18, 42, '#38bdf8', INK, 4); f.line(x1, y + 8, x1, y + 46, RED, 4, arrow=True); f.text(x1 + 10, y + 36, '9.8 N', RED, size=15)
        f.line(x0, y - 60 if d < .5 else y - 60, x1, y - 60, GREY, 1.5, both=True); f.text((x0 + x1)/2, y - 66, f'{d} m', GREY, 'middle', 15)
        w = 26*(9.81*d); f.text(530, y - 10, 'shoulder effort', GREY, size=14); f.rect(530, y, w*.9, 20, RED); f.text(530 + w*.9 + 8 if d < .5 else 530, y + (16 if d < .5 else 40), t, bold=True)
    return f


def steelyard():
    f = Fig(700, 280, 'Left: a steelyard balance, where a small counterweight far from the pivot balances a heavy load near it. Right: a robot arm, where a motor supplies the balancing torque instead.')
    f.text(30, 30, 'Steelyard (qarasṭūn)', bold=True); f.line(60, 110, 330, 110, INK, 7); f.path([(120, 110), (108, 60), (132, 60)], GREY, 2, GRID, True); f.dot(120, 110, 6, INK, '#fff')
    f.line(75, 113, 75, 150, GREY, 2); f.rect(48, 150, 54, 54, '#64748b', INK, 4); f.add('<text x="75" y="183" fill="#fff" text-anchor="middle" font-size="16">6 kg</text>'); f.line(300, 113, 300, 150, GREY, 2); f.rect(286, 150, 28, 28, BLUE, INK, 4); f.text(300, 200, '1.5 kg', BLUE, 'middle')
    f.line(75, 90, 120, 90, GREY, 1.5, both=True); f.text(66, 82, '1 unit', GREY, 'middle', 14); f.line(120, 90, 300, 90, GREY, 1.5, both=True); f.text(212, 82, '4 units', GREY, 'middle', 14); f.text(45, 245, '6 × 1 = 1.5 × 4, so it balances', GREEN)
    f.text(400, 30, 'Robot arm', bold=True); f.rect(400, 70, 18, 90, GRID); f.line(440, 110, 630, 110, '#1e3a8a', 13); f.dot(440, 110, 15, INK, '#fff')
    f.line(630, 118, 630, 150, GREY, 2); f.rect(608, 150, 44, 44, '#64748b', INK, 4); f.text(630, 215, 'load', at='middle')
    f.path([(440 + 32*math.cos(t), 110 - 32*math.sin(t)) for t in [math.radians(200 - 6*i) for i in range(26)]][::-1], BLUE, 4); f.line(411, 104, 409, 117, BLUE, 4, arrow=True)
    f.text(425, 62, 'motor torque', BLUE); f.text(400, 245, 'motor = counterweight', GREEN)
    return f


def torque_swing():
    f = Fig(700, 320, 'Animation: a 0.5 metre arm holding 1 kilogram swings from hanging down to straight up. The torque to hold it peaks at 4.9 newton-metres when the arm is level and is zero when it is vertical.')
    ox, oy, S = 140, 165, 100; N = 72; A = [90*math.sin(2*math.pi*i/N) for i in range(N + 1)]
    f.path([(ox + S*math.cos(math.radians(a)), oy - S*math.sin(math.radians(a))) for a in range(-90, 91, 5)], GRID, 2, dash='4 6')
    def inner():
        f.line(0, 0, S, 0, '#1e3a8a', 13); f.dot(S, 0, 13, INK, '#38bdf8')
    f.animate('s', [f'translate({ox}px,{oy}px) rotate({-a:.2f}deg)' for a in A], 9, inner, still=0)
    f.dot(ox, oy, 10, INK, '#fff'); f.text(30, 30, 'arm angle', bold=True)
    fx, fy = f.plot(340, 60, 320, 190, (-90, 90), (0, 6), 'angle from level', 'torque to hold it still (N·m)', [(-90, 'down'), (0, 'level'), (90, 'up')], [(0, '0'), (2, '2'), (4, '4')])
    f.path([(fx(a), fy(9.81*.5*math.cos(math.radians(a)))) for a in range(-90, 91, 3)], RED)
    f.animate('d', [f'translate({fx(a):.1f}px,{fy(9.81*.5*math.cos(math.radians(a))):.1f}px)' for a in A], 9, lambda: f.dot(0, 0, 8, INK, RED), still=0)
    return f


def torque_budget():
    f = Fig(700, 210, 'Shoulder torque for the two-link arm. Holding still takes 9.3 for the arm and 10.3 for the payload. Lifting at 4 radians per second squared adds 4.6.')
    k = 19; arm, load, acc = 9.81*.95, 9.81*1.05, 4.61
    for y, s, parts in ((60, 'hold still', ((arm, '#1e3a8a', 'arm 9.3'), (load, '#0f766e', 'payload 10.3'))), (130, 'lift', ((arm, '#1e3a8a', 'arm 9.3'), (load, '#0f766e', 'payload 10.3'), (acc, RED, '+4.6')))):
        x = 110; f.text(96, y + 26, s, at='end', bold=True)
        for v, c, t in parts:
            f.rect(x, y, k*v, 40, c); f.add(f'<text x="{n(x + k*v/2)}" y="{y + 26}" fill="#fff" text-anchor="middle" font-size="15">{t}</text>'); x += k*v
        f.text(x + 8, y + 26, f'{sum(p[0] for p in parts):.1f} N·m', bold=True)
    f.text(110, 34, 'Where the shoulder torque goes', GREY); f.text(110, 198, '+4.6 is the price of accelerating at 4 rad/s²', RED, size=15)
    return f


# ------------------------------------------------------------------------------------------------------------- calculus
smooth = lambda s: 3*s*s - 2*s**3


def slope_speed():
    f = Fig(660, 430, 'Animation: a dot follows a position curve while its tangent line tilts. Below, a second dot traces the speed, which is highest where the curve is steepest and zero where it is flat.')
    T, D = 2, .6; pos = lambda t: D*smooth(t/T); vel = lambda t: 6*D/T*(t/T)*(1 - t/T)
    ax, ay = f.plot(80, 40, 530, 150, (0, 2), (0, .7), '', 'position of the hand (m)', [(0, ''), (1, ''), (2, '')], [(0, '0'), (.3, '0.3'), (.6, '0.6')])
    bx, by = f.plot(80, 245, 530, 130, (0, 2), (0, .5), 'time (s)', 'speed of the hand (m/s) = slope of the curve above', [(0, '0'), (1, '1'), (2, '2')], [(0, '0'), (.45, '0.45')])
    P = [2*i/80 for i in range(81)]; f.path([(ax(t), ay(pos(t))) for t in P], BLUE); f.path([(bx(t), by(vel(t))) for t in P], RED)
    N = 80; ts = [1 - math.cos(math.pi*i/N*2) for i in range(N + 1)]
    ang = lambda t: math.degrees(math.atan2(vel(t)*(ay(0) - ay(1)), ax(1) - ax(0)))
    def tan(): f.line(-50, 0, 50, 0, RED, 3); f.dot(0, 0, 7, INK, BLUE)
    f.animate('t', [f'translate({ax(t):.1f}px,{ay(pos(t)):.1f}px) rotate({-ang(t):.2f}deg)' for t in ts], 8, tan, still=20)
    f.animate('v', [f'translate({bx(t):.1f}px,{by(vel(t)):.1f}px)' for t in ts], 8, lambda: f.dot(0, 0, 7, INK, RED), still=20)
    return f


def area_distance():
    f = Fig(700, 305, 'Speed against time, with the area under the curve filled by 5 wide bars that miss, then 20 narrow bars that nearly fit.')
    v = lambda t: .9*(t/2)*(1 - t/2)*2; tot = .9*2*2/6
    for ox, k in ((60, 5), (400, 20)):
        h = 2/k; est = sum(v(i*h) * h for i in range(k)); fx, fy = f.plot(ox, 60, 260, 140, (0, 2), (0, .5), 'time (s)', f'{k} slices', [(0, '0'), (1, '1'), (2, '2')], [(0, '0')])
        for i in range(k): f.rect(fx(i*h), fy(v(i*h)), fx(h) - fx(0), fy(0) - fy(v(i*h)), SOFT, '#60a5fa')
        f.path([(fx(2*i/60), fy(v(2*i/60))) for i in range(61)], RED); f.text(ox, 288, f'sum {est:.3g} m, exact {tot:g} m', size=15)
    return f


def drift():
    f = Fig(660, 310, 'A constant acceleration error of 0.01 metres per second squared becomes a position error that grows with time squared, reaching 18 metres after a minute.')
    fx, fy = f.plot(70, 50, 540, 200, (0, 60), (0, 20), 'time (s)', 'position error (m) from a sensor error of 0.01 m/s²', [(v, str(v)) for v in (0, 15, 30, 45, 60)], [(v, str(v)) for v in (0, 5, 10, 15, 20)])
    f.path([(fx(t), fy(.005*t*t)) for t in range(61)], RED)
    for t in (15, 30, 60): f.dot(fx(t), fy(.005*t*t), 5, RED); f.text(fx(t) - 10, fy(.005*t*t) - 10, f'{.005*t*t:.2g} m', RED, 'end')
    return f


def smooth_move():
    f = Fig(660, 470, 'Angle, speed and acceleration for a 90 degree move in 2 seconds. Speed peaks at 1.18 halfway. Acceleration starts at 2.36, falls in a straight line and ends at minus 2.36.')
    T, D = 2, math.pi/2; rows = ((lambda s: D*smooth(s), (0, 1.7), 'angle (rad)', BLUE, [(0, '0'), (D, '1.57')]), (lambda s: 6*D/T*s*(1 - s), (0, 1.35), 'speed (rad/s): slope of the angle', RED, [(0, '0'), (1.5*D/T, '1.18')]),
                                 (lambda s: 6*D/T**2*(1 - 2*s), (-2.6, 2.6), 'acceleration (rad/s²): slope of the speed', GREEN, [(-6*D/T**2, '-2.36'), (0, '0'), (6*D/T**2, '2.36')]))
    for i, (g, r, lab, c, yt) in enumerate(rows):
        fx, fy = f.plot(80, 35 + 142*i, 530, 95, (0, 2), r, 'time (s)' if i == 2 else '', lab, [(v, str(v) if i == 2 else '') for v in (0, 1, 2)], yt); f.path([(fx(2*k/60), fy(g(k/60))) for k in range(61)], c)
    return f


def jac_columns():
    f = Fig(660, 400, 'The two-link arm with its forearm up. Turning the shoulder moves the hand up and back, at right angles to the line from shoulder to hand. Turning the elbow moves the hand straight back.')
    x, y, S, V = 140, 345, 560, 330; e, h = f.arm(x, y, 0, math.pi/2, S, wall=True)
    f.line(x, y, *h, BLUE, 1.5, '6 5'); f.line(*h, h[0] - .3*V, h[1] - .4*V, BLUE, 5, arrow=True); f.line(*h, h[0] - .3*V, h[1], RED, 5, arrow=True); f.dot(*h, 8, INK, GREEN)
    f.text(h[0] - 60, h[1] - 112, 'column 1: shoulder only', BLUE); f.text(h[0] - 60, h[1] - 90, '(-0.3, 0.4)', BLUE)
    f.text(h[0] - 112, h[1] - 6, 'column 2: elbow only', RED, 'end'); f.text(h[0] - 112, h[1] + 16, '(-0.3, 0)', RED, 'end')
    f.text(h[0] + 16, h[1] + 8, 'hand', GREEN); f.text(e[0] + 16, e[1] + 6, 'elbow'); f.text(x - 10, y + 36, 'shoulder')
    return f


def step_error():
    f = Fig(660, 330, 'Error of a numerical slope against step size, on logarithmic scales. Shrinking the step helps until rounding takes over. The central difference is far more accurate than the forward one.')
    x0 = 1.0; ex = math.cos(x0); fx, fy = f.plot(90, 50, 520, 210, (-14, 0), (-13, 1), 'step size h', 'error in the slope of sin(x)', [(v, f'1e{v}') for v in (-14, -10, -6, -2)], [(v, f'1e{v}') for v in (-12, -8, -4, 0)])
    for g, c in ((lambda h: (math.sin(x0 + h) - math.sin(x0))/h, RED), (lambda h: (math.sin(x0 + h) - math.sin(x0 - h))/(2*h), BLUE)):
        pts = []
        for i in range(57):
            k = -14 + i/4; hs = [10**(k + j/40) for j in range(-5, 6)]; err = sum(abs(g(h) - ex) for h in hs)/11; pts.append((fx(k), fy(math.log10(max(err, 1e-13)))))
        f.path(pts, c)
    f.text(fx(-5.2), fy(-3.2), 'forward', RED); f.text(fx(-3.4), fy(-9.6), 'central', BLUE); f.text(fx(-13.6), fy(-8.6), 'step too small:', GREY, size=14); f.text(fx(-13.6), fy(-9.8), 'rounding wins', GREY, size=14)
    return f


def integrators():
    f = Fig(690, 330, 'Energy of a simulated spring over five swings. Explicit Euler gains energy until it has almost five times too much. Semi-implicit Euler wobbles around the true value. Fourth-order Runge-Kutta stays on it.')
    h = .05; N = int(round(5*2*math.pi/h)); fx, fy = f.plot(70, 50, 460, 210, (0, 5), (0, 5), 'swings', 'energy compared with the true value', [(v, str(v)) for v in range(6)], [(v, f'{v}×') for v in range(6)])
    def run(step):
        x, v, o = 1.0, 0.0, []
        for i in range(N + 1):
            o.append((fx(i*h/(2*math.pi)), fy(x*x + v*v))); x, v = step(x, v)
        return o
    def rk(x, v):
        k1 = (v, -x); k2 = (v + h/2*k1[1], -(x + h/2*k1[0])); k3 = (v + h/2*k2[1], -(x + h/2*k2[0])); k4 = (v + h*k3[1], -(x + h*k3[0]))
        return x + h/6*(k1[0] + 2*k2[0] + 2*k3[0] + k4[0]), v + h/6*(k1[1] + 2*k2[1] + 2*k3[1] + k4[1])
    f.path(run(lambda x, v: (x + h*v, v - h*x)), RED); f.path(run(lambda x, v: (x + h*(v - h*x), v - h*x)), BLUE, 3); f.path(run(rk), GREEN, 2, dash='7 5')
    f.text(fx(5) + 8, fy(4.75), 'explicit Euler', RED, size=15); f.text(fx(5) + 8, fy(1.35), 'semi-implicit', BLUE, size=15); f.text(fx(5) + 8, fy(.55), 'Runge-Kutta 4', GREEN, size=15)
    return f


def ik_steps(q=(0.1, 1.2), goal=(0.2, 0.5), k=5):
    """Gauss-Newton inverse kinematics; returns the joint angles after each step."""
    out = [q]
    for _ in range(k):
        a, b = q; x, y = L1*math.cos(a) + L2*math.cos(a + b), L1*math.sin(a) + L2*math.sin(a + b); ex, ey = goal[0] - x, goal[1] - y
        J = (-y, -L2*math.sin(a + b), x, L2*math.cos(a + b)); det = J[0]*J[3] - J[1]*J[2]
        q = (a + (J[3]*ex - J[1]*ey)/det, b + (-J[2]*ex + J[0]*ey)/det); out.append(q)
    return out


def ik_fig():
    qs = ik_steps(); goal = (.2, .5); f = Fig(680, 330, 'Five attempts at reaching a target. Each step uses the slopes at the current pose, and the hand lands closer each time.')
    hand = lambda a, b: (L1*math.cos(a) + L2*math.cos(a + b), L1*math.sin(a) + L2*math.sin(a + b)); x, y, S = 90, 290, 460
    for i, c in ((0, '#cbd5e1'), (1, '#94a3b8'), (len(qs) - 1, '#1e3a8a')):
        _, h = f.arm(x, y, *qs[i], S, c, c, w=11); f.text(h[0] + (-14 if i else 14), h[1] + 4, ('start', 'step 1')[i] if i < 2 else '', GREY, 'end' if i else 'start', 14)
    g = (x + S*goal[0], y - S*goal[1]); f.dot(*g, 11, RED, 'none', 4); f.text(g[0] - 20, g[1] - 14, 'target', RED, 'end'); f.text(450, 60, 'distance to target', bold=True)
    for i, q in enumerate(qs):
        v = 1000*math.dist(hand(*q), goal); f.text(450, 90 + 26*i, f'step {i}' if i else 'start', GREY, size=15); f.text(520, 90 + 26*i, f'{v:.3g} mm' if v > .001 else 'under 0.001 mm', size=15)
    return f


# ---------------------------------------------------------------------------------------------------------- probability
bell = lambda x, m, s: math.exp(-.5*((x - m)/s)**2)/(s*math.sqrt(2*math.pi))


def gauss(seed, count):
    """Normal random numbers from a small fixed generator, so every computer draws the same picture."""
    a, out = seed, []
    for _ in range(20):                                  # let the generator settle
        a = (a*48271) % 2147483647
    while len(out) < count:
        u = []
        for _ in range(2):
            a = (a*48271) % 2147483647; u.append(a/2147483647)
        r = math.sqrt(-2*math.log(u[0])); out += [r*math.cos(2*math.pi*u[1]), r*math.sin(2*math.pi*u[1])]
    return out[:count]


def readings():
    f = Fig(660, 330, 'Animation: a distance sensor reads the same wall again and again. The reading jumps about. Counted up, 400 readings form a bell shape around 50 centimetres.')
    zs = [50 + 2*z for z in gauss(7, 400)]; w = 1; fx, fy = f.plot(60, 70, 540, 190, (42, 58), (0, 92), 'reading (cm)', 'how often each reading came up, out of 400', [(v, str(v)) for v in (42, 46, 50, 54, 58)])
    for k in range(42, 58):
        c = sum(k <= z < k + w for z in zs); f.rect(fx(k), fy(c), fx(k + w) - fx(k), fy(0) - fy(c), SOFT, '#60a5fa')
    f.path([(fx(42 + 16*i/80), fy(400*w*bell(42 + 16*i/80, 50, 2))) for i in range(81)], RED); f.line(fx(50), fy(0), fx(50), 74, GREEN, 2, '6 5')
    run = [z for z in zs[:24]]; run.append(run[0])
    f.animate('r', [f'translate({fx(z):.1f}px,{fy(0) - 9:.1f}px)' for z in run], 22, lambda: f.dot(0, 0, 8, INK, '#facc15'), still=0)
    f.text(fx(50) + 8, 92, 'true distance', GREEN, size=14); f.text(60, 26, 'yellow dot: one reading at a time', GREY, size=14)
    return f


def streaks():
    f = Fig(700, 330, 'Chance of finishing a run of picks with no failure. At 90 percent success per pick it is 35 percent after 10. At 99 percent it is 37 percent after 100. At 99.9 percent it is 90 percent after 100.')
    fx, fy = f.plot(75, 50, 450, 210, (0, 100), (0, 1), 'picks in a row', 'chance that every pick worked', [(v, str(v)) for v in (0, 25, 50, 75, 100)], [(v/4, f'{25*v}%') for v in range(5)])
    for p, c, s, y in ((.9, RED, '90% each', .06), (.99, BLUE, '99% each', .37), (.999, GREEN, '99.9% each', .9)):
        f.path([(fx(k), fy(p**k)) for k in range(101)], c); f.text(fx(100) + 10, fy(y) + 5, s, c, size=15)
    f.dot(fx(100), fy(.99**100), 5, BLUE); return f


def false_alarms():
    f = Fig(700, 430, 'One thousand parts as small squares. 20 are bad, and 18 of those are flagged. Of the 980 good parts, 98 are flagged by mistake. So only 18 of 116 flagged parts are really bad.')
    n0 = 0
    for k, c in ((18, RED), (2, '#fca5a5'), (98, '#60a5fa'), (882, '#e2e8f0')):
        for _ in range(k):
            f.rect(30 + 12.8*(n0//20), 60 + 12.8*(n0 % 20), 10.5, 10.5, c); n0 += 1
    f.text(30, 36, '1,000 parts, one square each')
    for i, (c, s) in enumerate(((RED, '18 bad, flagged'), ('#fca5a5', '2 bad, missed'), ('#60a5fa', '98 good, flagged anyway'), ('#e2e8f0', '882 good, passed'))):
        x, y = 30 + 340*(i % 2), 336 + 30*(i//2); f.rect(x, y, 17, 17, c, GREY); f.text(x + 26, y + 15, s, size=15)
    f.text(30, 420, 'Flagged: 18 + 98 = 116. Really bad: 18 of 116, about 1 in 6.', bold=True, size=15)
    return f


def sigma_bands():
    f = Fig(660, 365, 'A bell curve with bands. 68 percent of readings fall within one standard deviation of the mean, 95 percent within two, and 99.7 percent within three.')
    fx, fy = f.plot(40, 40, 580, 200, (-3.6, 3.6), (0, .43), '', '', [(v, f'{v:+d}σ' if v else 'mean') for v in range(-3, 4)])
    for k, c in ((3, '#eff6ff'), (2, '#bfdbfe'), (1, '#60a5fa')):
        f.path([(fx(-k), fy(0))] + [(fx(-k + 2*k*i/60), fy(bell(-k + 2*k*i/60, 0, 1))) for i in range(61)] + [(fx(k), fy(0))], c, 0, c, True)
    f.path([(fx(-3.6 + 7.2*i/100), fy(bell(-3.6 + 7.2*i/100, 0, 1))) for i in range(101)], BLUE)
    for k, s in ((1, '68% of readings'), (2, '95%'), (3, '99.7%')):
        y = 268 + 26*k - 6; f.line(fx(-k), y, fx(k), y, GREY, 1.5, both=True); f.text(fx(0), y + 5, s, INK, 'middle', 14)
    return f


def fusion():
    f = Fig(660, 330, 'Two bell curves: a camera reading of 52 centimetres, wide, and a laser reading of 49, narrower. Combined they give 49.6, narrower than either.')
    fx, fy = f.plot(40, 50, 580, 210, (45, 59), (0, .5), 'distance to the cup (cm)', '', [(v, str(v)) for v in range(46, 60, 2)])
    for m, s, c, w in ((52, 2, RED, 3), (49, 1, BLUE, 3), (49.6, math.sqrt(.8), GREEN, 4.5)): f.path([(fx(45 + 14*i/140), fy(bell(45 + 14*i/140, m, s))) for i in range(141)], c, w)
    f.text(fx(53.6), fy(.17), 'camera: 52 ± 2', RED); f.text(fx(48.2), fy(.33), 'laser: 49 ± 1', BLUE, 'end'); f.text(fx(50.4), fy(.42), 'both: 49.6 ± 0.9', GREEN, bold=True)
    return f


def averaging():
    f = Fig(660, 330, 'Typical error of an average against the number of readings. Without bias it falls as one over the square root. With a 0.5 centimetre bias it levels off at 0.5.')
    fx, fy = f.plot(70, 50, 540, 210, (0, 100), (0, 2.1), 'readings averaged', 'typical error (cm)', [(v, str(v)) for v in (1, 25, 50, 75, 100)], [(v/2, f'{v/2:g}') for v in range(5)])
    f.path([(fx(k), fy(math.sqrt(4/k + .25))) for k in range(1, 101)], RED); f.path([(fx(k), fy(2/math.sqrt(k))) for k in range(1, 101)], BLUE); f.line(fx(0), fy(.5), fx(100), fy(.5), RED, 1.5, '6 5')
    f.text(fx(30), fy(.84), 'sensor also reads 0.5 cm long', RED); f.text(fx(58), fy(.05), 'random noise only', BLUE, size=15); return f


def wilson(k, m, z=1.96):
    p, d = k/m, 1 + z*z/m; c, h = (p + z*z/(2*m))/d, z*math.sqrt(p*(1 - p)/m + z*z/(4*m*m))/d
    return c - h, c + h


def trials():
    f = Fig(700, 280, 'Three tests that each show 90 percent success. After 10 tries the true rate could be 60 to 98 percent. After 100, 83 to 94. After 1000, 88 to 92.')
    fx = lambda v: 170 + 480*(v - .5)/.5
    for v in (.5, .6, .7, .8, .9, 1): f.line(fx(v), 45, fx(v), 220, GRID, 1); f.text(fx(v), 244, f'{100*v:.0f}%', GREY, 'middle', 14)
    for i, (k, m) in enumerate(((9, 10), (90, 100), (900, 1000))):
        a, b = wilson(k, m); y = 80 + 55*i; f.line(fx(a), y, fx(b), y, BLUE, 9); f.dot(fx(k/m), y, 7, INK, '#fff'); f.text(150, y + 6, f'{k:,} of {m:,}', at='end'); f.text(fx(a) - 8, y - 12, f'{100*a:.0f} to {100*b:.0f}%', BLUE, size=15)
    f.text(30, 28, 'True success rate the test cannot rule out (95%)', GREY, size=15); f.text(650, 270, 'success rate', GREY, 'end', 14)
    return f


DOORS = (3, 6, 14)


def corridor():
    """A grid Bayes filter on a 20-cell corridor. Returns the belief after each stage."""
    m = 20; b = [1/m]*m; out = [('1. Lost: every place is equally likely', b)]
    def see(b): c = [p*(.8 if i in DOORS else .1) for i, p in enumerate(b)]; s = sum(c); return [p/s for p in c]
    def move(b, k): return [.8*b[(i - k) % m] + .1*b[(i - k + 1) % m] + .1*b[(i - k - 1) % m] for i in range(m)]
    b = see(b); out.append(('2. It sees a door: three candidates', b)); b = move(b, 3); out.append(('3. It rolls 3 cells: belief shifts and blurs', b)); b = see(b); out.append(('4. It sees a door again: one place fits', b))
    return out


def corridor_fig():
    f = Fig(660, 590, 'A robot in a corridor with three doors. Its belief starts flat, peaks at three doors after seeing one, shifts and blurs as it moves, then peaks at a single door after seeing a second.')
    for i, (s, b) in enumerate(corridor()):
        y = 40 + 128*i; f.text(30, y - 8, s, size=15)
        for k, p in enumerate(b): f.rect(30 + 30*k, y + 88 - 88*p/.65, 27, 88*p/.65, GREEN if i == 3 and p == max(b) else '#60a5fa')
        f.line(30, y + 88, 630, y + 88, GREY, 1.5)
    for k in DOORS: f.rect(32 + 30*k, 520, 23, 40, '#fde68a', INK); f.dot(50 + 30*k, 541, 1.5, INK)
    f.line(30, 560, 630, 560, INK, 3); f.text(30, 584, 'the corridor, with its three doors', GREY, size=14)
    return f


def hand_cloud():
    f = Fig(700, 370, 'Left: the two-link arm with its forearm up. Right: a close-up of the hand. Small random joint errors spread it into a tilted oval cloud, and the oval computed from the Jacobian fits.')
    s = .02; J = (-.3, -.3, .4, 0); f.arm(70, 300, 0, math.pi/2, 480, wall=True); f.dot(262, 156, 8, INK, GREEN); f.text(70, 340, 'joint error: 0.02 rad each', GREY, size=14)
    ox, oy, S = 510, 180, 6.2; f.rect(355, 40, 310, 280, '#f8fafc', GRID); f.line(274, 150, 355, 60, GREY, 1.5, '5 5'); f.line(274, 162, 355, 300, GREY, 1.5, '5 5')
    f.line(355, oy, 665, oy, GRID, 1); f.line(ox, 40, ox, 320, GRID, 1); z = gauss(11, 600)
    for a, b in zip(z[::2], z[1::2]):
        if abs(S*1000*s*(J[0]*a + J[1]*b)) < 150 and abs(S*1000*s*(J[2]*a + J[3]*b)) < 135: f.add(f'<circle cx="{n(ox + S*1000*s*(J[0]*a + J[1]*b))}" cy="{n(oy - S*1000*s*(J[2]*a + J[3]*b))}" r="2.2" fill="#60a5fa"/>')
    f.path([(ox + S*2000*s*(J[0]*math.cos(t) + J[1]*math.sin(t)), oy - S*2000*s*(J[2]*math.cos(t) + J[3]*math.sin(t))) for t in [2*math.pi*i/72 for i in range(72)]], RED, 3, close=True)
    f.line(375, 303, 375 + 10*S, 303, INK, 3); f.text(375, 294, '10 mm', size=14); f.text(355, 30, 'the hand, close up', bold=True, size=15); f.text(355, 348, 'red: two-sigma oval from J', RED, size=15)
    return f


def recursive():
    f = Fig(660, 370, 'Twenty noisy readings of a fixed distance, and a running estimate that starts uncertain and closes in on the true value as its band narrows.')
    fx, fy = f.plot(65, 50, 545, 220, (0, 20), (43, 57), 'reading number', 'distance (cm)', [(v, str(v)) for v in (0, 5, 10, 15, 20)], [(v, str(v)) for v in (46, 50, 54)])
    m, v, z, up, lo, mid = 53.0, 16.0, [50 + 2*g for g in gauss(29, 20)], [], [], []
    for i in range(21):
        up.append((fx(i), fy(min(57, m + 2*math.sqrt(v))))); lo.append((fx(i), fy(max(43, m - 2*math.sqrt(v))))); mid.append((fx(i), fy(m)))
        if i < 20: k = v/(v + 4); m, v = m + k*(z[i] - m), (1 - k)*v
    f.path(up + lo[::-1], SOFT, 0, SOFT, True); f.line(fx(0), fy(50), fx(20), fy(50), GREEN, 2, '6 5'); f.path(mid, BLUE)
    for i, y in enumerate(z): f.dot(fx(i + 1), fy(y), 4, RED)
    f.text(65, 350, 'red: readings', RED, size=15); f.text(235, 350, 'blue: estimate ± 2σ', BLUE, size=15); f.text(490, 350, 'green: truth', GREEN, size=15)
    return f


# ----------------------------------------------------------------------------------------------- rotations and transforms
def turning_arrow():
    f = Fig(680, 380, 'Animation: an arrow of length one turns about its tail. Its shadow on the horizontal axis is the cosine of the angle, and on the vertical axis the sine.')
    ox, oy, S, N = 230, 200, 140, 72; A = [360*i/N for i in range(N + 1)]
    f.path([(ox + S*math.cos(math.radians(a)), oy - S*math.sin(math.radians(a))) for a in range(0, 361, 5)], GRID, 2); f.line(ox - 170, oy, ox + 175, oy, GREY, 1.5); f.line(ox, oy + 170, ox, oy - 175, GREY, 1.5)
    f.animate('w', [f'translate({ox}px,{oy}px) rotate({-a:.1f}deg)' for a in A], 12, lambda: f.line(0, 0, S, 0, INK, 6, arrow=True), still=7)
    f.animate('c', [f'translate({ox + S*math.cos(math.radians(a)):.1f}px,{oy}px)' for a in A], 12, lambda: f.dot(0, 0, 9, INK, BLUE), still=7)
    f.animate('s', [f'translate({ox}px,{oy - S*math.sin(math.radians(a)):.1f}px)' for a in A], 12, lambda: f.dot(0, 0, 9, INK, RED), still=7)
    f.text(430, 150, 'blue: how far right', BLUE); f.text(430, 176, '= cosine', BLUE); f.text(430, 226, 'red: how far up', RED); f.text(430, 252, '= sine', RED); f.text(430, 80, 'length always 1', INK)
    return f


def axes_landing():
    f = Fig(660, 380, 'After a turn of 30 degrees, the right arrow lands at (cos, sin) = (0.87, 0.50) and the up arrow at (minus sin, cos) = (-0.50, 0.87).')
    ox, oy, S = 270, 310, 230; c, s = math.cos(math.pi/6), math.sin(math.pi/6); m = lambda x, y: (ox + S*x, oy - S*y)
    f.path([m(math.cos(math.radians(a)), math.sin(math.radians(a))) for a in range(0, 136, 3)], GRID, 2)
    f.line(*m(0, 0), *m(1, 0), '#93c5fd', 4, arrow=False); f.line(*m(0, 0), *m(0, 1), '#fdba74', 4)
    f.line(*m(c, s), *m(c, 0), BLUE, 2, '6 5'); f.line(*m(-s, c), *m(-s, 0), RED, 2, '6 5'); f.line(*m(0, 0), *m(c, s), BLUE, 6, arrow=True); f.line(*m(0, 0), *m(-s, c), RED, 6, arrow=True)
    f.path([m(.3*math.cos(math.radians(a)), .3*math.sin(math.radians(a))) for a in range(0, 31, 3)], INK, 2); f.text(*m(.33, .07), '30°')
    f.text(m(c, s)[0] + 12, m(c, s)[1] - 6, '(0.87, 0.50)', BLUE); f.text(m(-s, c)[0] - 12, m(-s, c)[1] - 8, '(-0.50, 0.87)', RED, 'end'); f.text(m(1, 0)[0] + 8, m(1, 0)[1] + 6, 'right', GREY, size=14); f.text(*m(.02, 1.04), 'up', GREY, size=14)
    f.text(m(c, 0)[0] - 8, oy + 26, 'cos', BLUE, 'middle', 15); f.text(m(-s, 0)[0], oy + 26, '-sin', RED, 'middle', 15)
    return f


def rx(a, p): c, s = math.cos(a), math.sin(a); return (p[0], c*p[1] - s*p[2], s*p[1] + c*p[2])
def rz(a, p): c, s = math.cos(a), math.sin(a); return (c*p[0] - s*p[1], s*p[0] + c*p[1], p[2])
def iso(p, S): return ((p[1] - p[0]*.55)*S*.95, -(p[2] - p[0]*.42 - 0*p[1])*S)


def book(f, ox, oy, turn, S=48):
    """A book, 2 wide, 3 tall, 0.6 thick, seen from the front right; `turn` maps a point of the book to the world."""
    W, H, D = 1.0, 1.5, .3; pts = {(a, b, c): turn((a*D, b*W, c*H)) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)}
    faces = [((1, 0, 0), BLUE, 'front'), ((-1, 0, 0), '#93c5fd', 'back'), ((0, 1, 0), '#e2e8f0', ''), ((0, -1, 0), GREY, 'spine'), ((0, 0, 1), '#fdba74', 'top'), ((0, 0, -1), '#cbd5e1', '')]
    view = (.75, .35, .6)
    for nrm, col, name in sorted(faces, key=lambda q: sum(a*b for a, b in zip(turn(q[0]), view))):
        if sum(a*b for a, b in zip(turn(nrm), view)) <= 1e-9: continue
        k = [i for i in range(3) if nrm[i]][0]; o = [i for i in range(3) if i != k]; q = []
        for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            c = [0, 0, 0]; c[k] = nrm[k]; c[o[0]] = u; c[o[1]] = v; x, y = iso(pts[tuple(c)], S); q.append((ox + x, oy + y))
        f.path(q, INK, 2, col, True)


def book_two_ways():
    q = math.pi/2; f = Fig(700, 525, 'A book turned two ways. Tipping it over and then turning it left ends in a different pose from turning it left and then tipping it over.')
    rows = ((95, 'Tip, then turn', (lambda p: p, lambda p: rx(q, p), lambda p: rz(q, rx(q, p)))), (330, 'Turn, then tip', (lambda p: p, lambda p: rz(q, p), lambda p: rx(q, rz(q, p)))))
    for y, s, turns in rows:
        f.text(24, y - 62, s, bold=True)
        for i, g in enumerate(turns): book(f, 130 + 225*i, y + 40, g, 46)
        for i in range(2): f.line(212 + 225*i, y + 40, 262 + 225*i, y + 40, GREY, 3, arrow=True)
    f.text(24, 508, 'same two turns, different order, different pose', GREY, size=15)
    return f


def two_views():
    f = Fig(700, 330, 'Left: the robot stays and the cup is carried round it by 30 degrees to the left. Right: the cup stays and the robot turns 30 degrees to the right. In both, the robot sees the cup at the same place.')
    d = math.radians(30)
    for ox, title, ra, c0, c1 in ((165, 'the cup moves', 0, 0, d), (515, 'the robot turns', -d, 0, 0)):
        oy, S = 215, 135; f.text(ox, 34, title, at='middle', bold=True); f.dot(ox, oy, 20, INK, SOFT)
        if ra: f.line(ox, oy, ox + 95, oy, GRID, 4, '6 5')
        f.line(ox, oy, ox + 95*math.cos(ra), oy - 95*math.sin(ra), INK, 5, arrow=True); f.text(ox + 100*math.cos(ra) + (6 if ra else 0), oy - 100*math.sin(ra) + (18 if ra else 26), 'ahead', size=14)
        if c1: f.dot(ox + S*math.cos(c0), oy - S*math.sin(c0), 9, GRID); f.path([(ox + S*math.cos(a*d/10), oy - S*math.sin(a*d/10)) for a in range(1, 9)], GREY, 2, dash='5 5')
        f.dot(ox + S*math.cos(c1), oy - S*math.sin(c1), 10, GREEN); f.text(ox + S*math.cos(c1) + 4, oy - S*math.sin(c1) - 18, 'cup', GREEN, 'middle')
    f.text(350, 318, 'either way: the cup is 30° left of ahead', GREY, 'middle', 15)
    return f


def tusi():
    f = Fig(660, 340, 'Animation: an arm with two equal links. The shoulder turns one way and the elbow turns back twice as fast. The hand slides back and forth along a straight line.')
    ox, oy, L, N = 330, 170, 125, 80; A = [360*i/N for i in range(N + 1)]
    f.path([(ox + L*math.cos(math.radians(a)), oy - L*math.sin(math.radians(a))) for a in range(0, 361, 5)], GRID, 2, dash='4 6')
    f.line(ox - 2*L, oy, ox + 2*L, oy, GREEN, 3, '8 6')
    f.animate('o', [f'translate({ox}px,{oy}px) rotate({-a:.1f}deg)' for a in A], 12, lambda: f.line(0, 0, L, 0, '#1e3a8a', 13), still=8)
    e = [(ox + L*math.cos(math.radians(a)), oy - L*math.sin(math.radians(a))) for a in A]
    def fore(): f.line(0, 0, L, 0, '#3b82f6', 10); f.dot(0, 0, 9, INK, '#fff'); f.dot(L, 0, 10, INK, GREEN)
    f.animate('i', [f'translate({x:.1f}px,{y:.1f}px) rotate({a:.1f}deg)' for (x, y), a in zip(e, A)], 12, fore, still=8)
    f.dot(ox, oy, 10, INK, '#fff'); f.text(20, 32, 'two turns, one straight line'); f.text(640, 325, 'dashed circle: path of the elbow', GREY, 'end', 14)
    return f


def rodrigues():
    f = Fig(700, 370, 'A vector turning about a slanted axis traces a cone. The part along the axis stays. Only the part at right angles to the axis goes round, in a circle.')
    ax = (.3, .35, .887); k = math.sqrt(sum(a*a for a in ax)); ax = tuple(a/k for a in ax); v = (.55, 1.05, .55); S = 165; ox, oy = 215, 325
    dot = sum(a*b for a, b in zip(ax, v)); par = tuple(dot*a for a in ax); per = tuple(a - b for a, b in zip(v, par)); cr = (ax[1]*per[2] - ax[2]*per[1], ax[2]*per[0] - ax[0]*per[2], ax[0]*per[1] - ax[1]*per[0])
    at = lambda t: tuple(p + math.cos(t)*a + math.sin(t)*b for p, a, b in zip(par, per, cr)); m = lambda p: (ox + iso(p, S)[0], oy + iso(p, S)[1]); th = math.radians(80)
    f.path([m(at(2*math.pi*i/60)) for i in range(60)], GRID, 2, '#f8fafc', True); f.path([m(at(th*i/20)) for i in range(21)], RED, 4)
    f.line(*m((0, 0, 0)), *m(tuple(1.75*a for a in ax)), INK, 3, arrow=True); f.line(*m((0, 0, 0)), *m(par), GREEN, 7); f.line(*m(par), *m(v), BLUE, 3, '6 5'); f.line(*m(par), *m(at(th)), RED, 3, '6 5')
    f.line(*m((0, 0, 0)), *m(v), BLUE, 5, arrow=True); f.line(*m((0, 0, 0)), *m(at(th)), RED, 5, arrow=True); f.text(m(v)[0] + 12, m(v)[1] + 6, 'before', BLUE); f.text(m(at(th))[0] + 14, m(at(th))[1] - 6, 'after', RED)
    x, y = m(tuple(1.75*a for a in ax)); f.text(x + 12, y + 6, 'axis'); f.text(410, 300, 'green: along the axis, stays', GREEN, size=15); f.text(410, 326, 'dashed: across it, goes round', GREY, size=15)
    return f


def spiral_out():
    f = Fig(660, 350, 'An arrow tip turned in small steps. Adding the change at each step makes it spiral outward to 1.4 times its length after one turn. Multiplying by a true rotation keeps it on the circle.')
    ox, oy, S, h = 210, 180, 105, 2*math.pi/60; pt = lambda x, y: (ox + S*x, oy - S*y); x, y, bad = 1.0, 0.0, [pt(1, 0)]
    for _ in range(60): x, y = x - h*y, y + h*x; bad.append(pt(x, y))
    f.path([pt(math.cos(2*math.pi*i/60), math.sin(2*math.pi*i/60)) for i in range(61)], BLUE, 3.5); f.path(bad, RED); f.dot(*bad[-1], 6, RED); f.dot(*pt(1, 0), 6, BLUE); f.dot(ox, oy, 4)
    g = math.hypot(x, y); f.text(390, 120, 'add small changes:', RED); f.text(390, 146, f'{g:.2f} times as long', RED); f.text(390, 172, 'after one turn', RED); f.text(390, 236, 'multiply by rotations:', BLUE); f.text(390, 262, 'length stays 1', BLUE)
    return f


def robot(f, x, y, a, S=1.0, c=SOFT):
    f.dot(x, y, 17*S, INK, c); f.line(x, y, x + 40*S*math.cos(a), y - 40*S*math.sin(a), INK, 4, arrow=True)


def ball_ahead():
    f = Fig(660, 400, 'A robot at (2, 1) faces up. A ball is 3 ahead of it and 1 to its left. On the map the ball is at (1, 4).')
    m = lambda x, y: (80 + 62*x, 345 - 62*y)
    for i in range(6): f.line(*m(i, 0), *m(i, 5), GRID, 1); f.text(m(i, 0)[0], 368, str(i), GREY, 'middle', 14); f.line(*m(0, i), *m(5, i), GRID, 1); f.text(68, m(0, i)[1] + 5, str(i), GREY, 'end', 14)
    f.line(*m(0, 0), *m(2, 1), GREY, 3, '7 5', arrow=True); f.line(*m(2, 1), *m(2, 4), BLUE, 4, '8 6'); f.line(*m(2, 4), *m(1, 4), RED, 4, '8 6'); robot(f, *m(2, 1), math.pi/2); f.dot(*m(1, 4), 11, GREEN)
    f.text(m(2, 2.4)[0] + 12, m(2, 2.4)[1], '3 ahead', BLUE); f.text(m(1.5, 4)[0], m(1.5, 4)[1] - 12, '1 left', RED, 'middle'); f.text(m(1, 4)[0] - 18, m(1, 4)[1] - 14, 'ball', GREEN, 'end'); f.text(m(2, 1)[0] + 26, m(2, 1)[1] + 8, 'robot, facing up')
    f.text(420, 120, 'robot says (3, 1)'); f.text(420, 150, 'map says (1, 4)', GREEN, bold=True)
    return f


def frame_chain():
    f = Fig(700, 380, 'A chain of frames: base to elbow, elbow to hand, hand to camera, camera to cup. Following the links gives the cup in the base frame.')
    P = [((80, 310), 0, 'base', INK), ((300, 310), math.pi/2, 'elbow', INK), ((300, 145), math.pi/2, 'hand', INK), ((352, 105), 0, 'camera', RED), ((590, 70), None, 'cup', GREEN)]
    f.arm(80, 310, 0, math.pi/2, 550, '#cbd5e1', '#cbd5e1'); f.rect(46, 270, 20, 80, GRID)
    for (a, _, _, _), (b, _, _, _) in zip(P, P[1:]): f.line(*a, *b, GREY, 2.5, '7 5')
    f.line(80, 310, 590, 78, BLUE, 3.5, arrow=True); f.text(392, 232, 'what the robot needs:', BLUE); f.text(392, 257, 'base to cup', BLUE)
    for (x, y), a, s, c in P:
        if a is None: f.dot(x, y, 12, GREEN); f.text(x + 4, y - 22, s, GREEN, 'middle', bold=True); continue
        f.line(x, y, x + 42*math.cos(a), y - 42*math.sin(a), BLUE, 4, arrow=True); f.line(x, y, x - 42*math.sin(a), y - 42*math.cos(a), RED, 4, arrow=True); f.dot(x, y, 5, INK)
    f.text(86, 342, 'base'); f.text(314, 330, 'elbow'); f.text(316, 178, 'hand'); f.text(402, 128, 'camera')
    return f


def angle_lever():
    f = Fig(660, 300, 'Hand error caused by a small angle error, against reach. One degree costs 14 millimetres at 0.8 metres of reach.')
    fx, fy = f.plot(70, 50, 450, 180, (0, 1), (0, 36), 'reach (m)', 'miss at the hand (mm)', [(v/4, f'{v/4:g}') for v in range(5)], [(v, str(v)) for v in (0, 10, 20, 30)])
    for d, c in ((.5, GREEN), (1, BLUE), (2, RED)): f.path([(fx(0), fy(0)), (fx(1), fy(1000*math.radians(d)))], c); f.text(fx(1) + 8, fy(1000*math.radians(d)) + 6, f'{d:g}° error', c)
    f.dot(fx(.8), fy(800*math.radians(1)), 6, BLUE); f.text(fx(.8) - 4, fy(14) + 28, '14 mm', BLUE, 'middle', 15)
    return f


def arc_steps():
    f = Fig(660, 370, 'A robot drives in a circle. Updating with straight steps drifts outside the true path. Updating with the matrix exponential lands on it exactly.')
    ox, oy, S = 205, 325, 135; m = lambda x, y: (ox + S*x, oy - S*y); h = .5; x = y = a = 0.0; e = [(0, 0)]
    for _ in range(10): x, y, a = x + h*math.cos(a), y + h*math.sin(a), a + h; e.append((x, y))
    f.path([m(math.sin(5*i/80), 1 - math.cos(5*i/80)) for i in range(81)], BLUE, 4); f.path([m(*p) for p in e], RED, 2.5)
    for p in e: f.dot(*m(*p), 4, RED)
    for i in range(11): f.dot(*m(math.sin(h*i), 1 - math.cos(h*i)), 5, INK, BLUE)
    d = math.dist(e[-1], (math.sin(5), 1 - math.cos(5))); f.text(405, 110, 'straight steps:', RED); f.text(405, 136, f'{d:.2f} m off after 10', RED); f.text(405, 200, 'exponential:', BLUE); f.text(405, 226, 'exact at every step', BLUE); f.text(ox - 8, oy + 28, 'start', GREY, size=14)
    return f


# -------------------------------------------------------------------------------------------------- forward kinematics
def hand(q1, q2, l1=L1, l2=L2): return l1*math.cos(q1) + l2*math.cos(q1 + q2), l1*math.sin(q1) + l2*math.sin(q1 + q2)


def walk_the_arm():
    f = Fig(700, 390, 'Walking along the arm. From the shoulder, face 30 degrees and walk 0.4 metres to the elbow. Turn 45 degrees more and walk 0.3 metres. You arrive at the hand, at (0.42, 0.49).')
    ox, oy, S, a, b = 90, 335, 560, math.radians(30), math.radians(45); f.line(ox, oy, 560, oy, GRID, 2)
    e, h = f.arm(ox, oy, a, b, S); x, y = hand(a, b)
    f.line(*e, e[0] + 95*math.cos(a), e[1] - 95*math.sin(a), GREY, 2, '6 5')
    for (cx, cy), s, w, r, c, tx, ty in (((ox, oy), 0, a, 78, BLUE, 14, 2), (e, a, b, 62, RED, 12, 4)):
        f.path([(cx + r*math.cos(s + w*i/20), cy - r*math.sin(s + w*i/20)) for i in range(21)], c, 3); m = s + w/2
        f.text(cx + r*math.cos(m) + tx, cy - r*math.sin(m) + ty, '30°' if c == BLUE else '45° more', c)
    f.dot(*h, 10, INK, GREEN); f.text(h[0] + 18, h[1] - 6, f'hand ({x:.2f}, {y:.2f})', GREEN, bold=True); f.text(ox - 10, oy + 36, 'shoulder'); f.text(e[0] + 8, e[1] + 34, 'elbow')
    f.text(18, 34, '1. face 30°, walk 0.4', BLUE); f.text(18, 62, '2. turn 45° more, walk 0.3', RED)
    return f


def arm_traces():
    f = Fig(660, 370, 'Animation: the shoulder and elbow swing back and forth. The two angles at each moment fix one place for the hand, which traces a closed loop.')
    ox, oy, S, N = 375, 320, 390, 96
    q = [(math.radians(75 + 45*math.sin(2*math.pi*i/N)), math.radians(60*math.sin(4*math.pi*i/N) + 20)) for i in range(N + 1)]
    f.path([(ox + S*hand(*a)[0], oy - S*hand(*a)[1]) for a in q], GREEN, 3, dash='4 6')
    f.animate('u', [f'translate({ox}px,{oy}px) rotate({-math.degrees(a):.1f}deg)' for a, _ in q], 12, lambda: f.line(0, 0, S*L1, 0, '#1e3a8a', 14), still=6)
    e = [(ox + S*L1*math.cos(a), oy - S*L1*math.sin(a), a + b) for a, b in q]
    def fore(): f.line(0, 0, S*L2, 0, '#3b82f6', 11); f.dot(0, 0, 9, INK, '#fff'); f.dot(S*L2, 0, 10, INK, GREEN)
    f.animate('v', [f'translate({x:.1f}px,{y:.1f}px) rotate({-math.degrees(a):.1f}deg)' for x, y, a in e], 12, fore, still=6)
    f.dot(ox, oy, 10, INK, '#fff'); f.text(18, 34, 'two angles in,'); f.text(18, 60, 'one hand position out', GREEN)
    return f


def reach_ring():
    f = Fig(680, 400, 'Everywhere the hand can reach, seen from above: a ring with outer radius 0.7 metres and inner radius 0.1 metres. The hole in the middle is out of reach.')
    ox, oy, S = 200, 200, 250; f.dot(ox, oy, 0.7*S, BLUE, SOFT, 2); f.dot(ox, oy, n(0.1*S), BLUE, '#fff', 2)
    for a, b, c in ((200, math.pi, ('#94a3b8', '#cbd5e1')), (35, 0, ('#1e3a8a', '#3b82f6'))): f.dot(*f.arm(ox, oy, math.radians(a), b, S, *c, w=11)[1], 8, INK, GREEN)
    f.text(395, 110, 'arm straight:'); f.text(395, 136, '0.4 + 0.3 = 0.7 m', BLUE, bold=True); f.text(395, 206, 'arm folded:', GREY); f.text(395, 232, '0.4 - 0.3 = 0.1 m', BLUE, bold=True); f.text(395, 302, 'the small hole is'); f.text(395, 328, 'out of reach')
    return f


def angles_add():
    f = Fig(700, 370, 'The elbow sensor measures 45 degrees from the line of the upper arm. Measured from the floor, the forearm stands at 30 plus 45, which is 75 degrees.')
    ox, oy, S, a, b = 80, 320, 520, math.radians(30), math.radians(45); e, _ = f.arm(ox, oy, a, b, S, w=12); f.line(ox, oy, 330, oy, GRID, 2)
    f.line(*e, e[0] + 150, e[1], GREY, 2, '6 5'); f.line(*e, e[0] + 150*math.cos(a), e[1] - 150*math.sin(a), GREY, 2, '6 5')
    arc = lambda c, r, s, w, k: f.path([(c[0] + r*math.cos(s + w*i/24), c[1] - r*math.sin(s + w*i/24)) for i in range(25)], k, 3)
    arc((ox, oy), 80, 0, a, BLUE); arc(e, 60, a, b, RED); arc(e, 112, 0, a + b, GREEN)
    f.text(ox + 92, oy - 18, 'q1 = 30°', BLUE); f.text(e[0] + 8, e[1] + 34, 'elbow'); f.text(445, 60, 'elbow sensor:', RED); f.text(445, 86, 'q2 = 45°', RED); f.text(445, 150, 'from the floor:', GREEN); f.text(445, 176, 'q1 + q2 = 75°', GREEN, bold=True)
    return f


def arm3(q, L=(.3, .4, .3)):
    """Joint positions of the three-joint arm: turntable, shoulder, elbow, hand."""
    c, s = math.cos(q[0]), math.sin(q[0]); r = L[1]*math.cos(q[1]); z = L[0] + L[1]*math.sin(q[1]); r2 = r + L[2]*math.cos(q[1] + q[2]); z2 = z + L[2]*math.sin(q[1] + q[2])
    return [(0, 0, 0), (0, 0, L[0]), (r*c, r*s, z), (r2*c, r2*s, z2)]


def spatial_arm():
    f = Fig(700, 420, 'A three-joint arm on a turntable. At home it reaches toward you. With the turntable at 90 degrees and the elbow at 90 degrees, the hand is at (0, 0.4, 0.6).')
    S = 440; m = lambda p: (250 + iso(p, S)[0], 300 + iso(p, S)[1])
    for a, s, dx, dy in (((.42, 0, 0), 'x', -18, 14), ((0, .62, 0), 'y', 10, 6)): f.line(*m((0, 0, 0)), *m(a), GREY, 2.5, arrow=True); f.text(m(a)[0] + dx, m(a)[1] + dy, s, GREY)
    for q, c1, c2 in (((0, 0, 0), '#cbd5e1', '#cbd5e1'), ((math.pi/2, 0, math.pi/2), '#1e3a8a', '#3b82f6')):
        P = [m(p) for p in arm3(q)]
        for k, (a, b) in enumerate(zip(P, P[1:])): f.path([a, b], ('#64748b', c1, c2)[k], 14 - 2*k)
        for p in P[1:3]: f.dot(*p, 8, INK, '#fff')
        f.dot(*P[3], 9, INK, '#cbd5e1' if c1 == '#cbd5e1' else GREEN)
        if c1 == '#cbd5e1': f.text(P[3][0] - 10, P[3][1] + 38, 'home (0.7, 0, 0.3)', GREY, 'middle', 15)
        else: f.text(P[3][0] + 18, P[3][1] + 6, 'hand (0, 0.4, 0.6)', GREEN, bold=True); f.text(P[2][0] + 18, P[2][1] + 8, 'elbow: 90°')
    x, y = m((0, 0, .3)); f.text(x - 18, y - 14, 'shoulder: 0°', at='end'); x, y = m((0, 0, 0)); f.text(x + 18, y - 22, 'turntable: 90°')
    return f


def error_costs():
    f = Fig(680, 300, 'Hand error from one fault at a time, arm at (0, 90 degrees). Shoulder zero off by 1 degree: 8.7 mm. Elbow zero off by 1 degree: 5.2 mm. Link 1 mm too long: 1 mm. One count of a 12-bit encoder at the shoulder: 0.8 mm.')
    q, h0, deg = (0, math.pi/2), hand(0, math.pi/2), math.radians
    rows = (('shoulder zero off by 1°', hand(q[0] + deg(1), q[1]), RED), ('elbow zero off by 1°', hand(q[0], q[1] + deg(1)), RED), ('link 1 mm too long', hand(*q, l1=L1 + .001), BLUE), ('one encoder count (12-bit)', hand(q[0] + 2*math.pi/4096, q[1]), BLUE))
    for i, (s, h, c) in enumerate(rows):
        d, y = 1000*math.dist(h, h0), 60 + 58*i; f.text(272, y + 23, s, INK, 'end', 15); f.rect(286, y, 34*d, 32, c, r=3); f.text(296 + 34*d, y + 23, f'{d:.1f} mm', c)
    f.text(18, 32, 'miss at the hand', GREY, size=15)
    return f


def far_joint_first():
    f = Fig(720, 330, 'Start with the arm straight. Turn the elbow by 60 degrees, then turn the whole arm about the shoulder by 40 degrees. While the elbow turns, its axis is still where it was at home.')
    S, a, b = 255, math.radians(40), math.radians(60)
    for ox, q, title, c in ((30, (0, 0), 'home', INK), (262, (0, b), '1. elbow 60°', RED), (510, (a, b), '2. shoulder 40°', BLUE)):
        f.text(ox, 34, title, c, bold=True); y = 270
        if ox > 30: f.arm(ox + 12, y, *((0, 0) if ox == 262 else (0, b)), S, '#e2e8f0', '#e2e8f0', w=11)
        e, h = f.arm(ox + 12, y, *q, S, w=11); f.dot(*h, 8, INK, GREEN); k = e if ox == 262 else (ox + 12, y)
        if ox > 30: f.dot(*k, 14, c, 'none', 3)
    f.text(262, 312, 'axis still at home', RED, size=14); f.text(510, 312, 'axis never moves', BLUE, size=14)
    return f


def nearly_parallel():
    f = Fig(680, 340, 'Two joint axes 0.4 metres apart. If one is tilted toward the other by one degree they meet 23 metres away, by a tenth of a degree 229 metres away. When exactly parallel they never meet.')
    lx = lambda v: math.log10(v); fx, fy = f.plot(90, 50, 420, 210, (-2, 1), (0, 4), 'tilt between the axes (degrees)', 'where the axes cross (m from the base)', [(-2, '0.01'), (-1, '0.1'), (0, '1'), (1, '10')], [(0, '1'), (1, '10'), (2, '100'), (3, '1000')])
    d = lambda v: L1/math.tan(math.radians(v)); f.path([(fx(lx(v)), fy(lx(d(v)))) for v in (.01, .1, 1, 10)], RED)
    for v in (.1, 1): f.dot(fx(lx(v)), fy(lx(d(v))), 6, RED); f.text(fx(lx(v)) + 12, fy(lx(d(v))) - 10, f'{d(v):.0f} m', RED)
    return f


def solve(A, b):
    M = [r[:] + [v] for r, v in zip(A, b)]; k = len(b)
    for i in range(k):
        p = max(range(i, k), key=lambda r: abs(M[r][i])); M[i], M[p] = M[p], M[i]
        for r in range(k):
            if r != i: g = M[r][i]/M[i][i]; M[r] = [x - g*y for x, y in zip(M[r], M[i])]
    return [M[i][k]/M[i][i] for i in range(k)]


def calibrated():
    f = Fig(700, 380, 'Miss at the hand for 40 new poses, in millimetres, on two targets. Before calibration the misses spread several millimetres from the centre. After it they sit within half a millimetre.')
    g = gauss(4, 160); u = [((37*i) % 101/101, (61*i) % 103/103) for i in range(1, 81)]; Q = [(math.radians(170*a), math.radians(-130 + 260*b)) for a, b in u]
    true = (math.radians(1.0), math.radians(-.6), L1 + .002, L2 - .001); F = lambda q, p: hand(q[0] + p[0], q[1] + p[1], p[2], p[3])
    Y = [tuple(v + 2e-4*g[2*i + k] for k, v in enumerate(F(q, true))) for i, q in enumerate(Q)]; p = [0, 0, L1, L2]
    for _ in range(4):
        J, r = [], []
        for q, y in zip(Q[:40], Y[:40]):
            a, b = F(q, p), 1e-6; D = [F(q, [v + b*(i == j) for i, v in enumerate(p)]) for j in range(4)]
            for k in (0, 1): J.append([(d[k] - a[k])/b for d in D]); r.append(y[k] - a[k])
        p = [v + s for v, s in zip(p, solve([[sum(R[i]*R[j] for R in J) for j in range(4)] for i in range(4)], [sum(R[i]*e for R, e in zip(J, r)) for i in range(4)]))]
    for ox, par, s, c in ((180, (0, 0, L1, L2), 'before', RED), (520, p, 'after', GREEN)):
        for k in (15, 10, 5): f.dot(ox, 205, 9.5*k, GRID, '#fff', 1.5)
        f.line(ox - 150, 205, ox + 150, 205, GRID, 1); f.line(ox, 55, ox, 355, GRID, 1); f.text(ox, 38, s, c, 'middle', bold=True)
        for q, y in zip(Q[40:], Y[40:]): h = F(q, par); f.dot(ox + 9500*(y[0] - h[0]), 205 - 9500*(y[1] - h[1]), 4, c)
    f.text(350, 372, 'rings every 5 mm', GREY, 'middle', 14)
    return f


FIGURES = {
    LA + 'matrix_moves_the_grid.svg': matrix_moves, LA + 'matrix_in_motion.svg': matrix_animated, LA + 'order_matters.svg': order_matters, LA + 'squashed_flat.svg': squash,
    LA + 'camera_to_base.svg': frames_fig, LA + 'turn_stretch_turn.svg': svd_steps, LA + 'damping_near_singularity.svg': damping,
    TQ + 'near_and_far.svg': near_far, TQ + 'steelyard_and_arm.svg': steelyard, TQ + 'torque_as_the_arm_swings.svg': torque_swing, TQ + 'shoulder_torque_budget.svg': torque_budget,
    CA + 'slope_is_speed.svg': slope_speed, CA + 'area_is_distance.svg': area_distance, CA + 'drift_from_a_small_error.svg': drift, CA + 'smooth_move.svg': smooth_move,
    CA + 'jacobian_columns.svg': jac_columns, CA + 'step_size_error.svg': step_error, CA + 'energy_of_integrators.svg': integrators, CA + 'reaching_by_slopes.svg': ik_fig,
    PR + 'many_readings.svg': readings, PR + 'picks_in_a_row.svg': streaks, PR + 'false_alarms.svg': false_alarms, PR + 'one_two_three_sigma.svg': sigma_bands,
    PR + 'two_sensors_one_answer.svg': fusion, PR + 'limits_of_averaging.svg': averaging, PR + 'how_many_trials.svg': trials, PR + 'finding_itself_in_a_corridor.svg': corridor_fig,
    RO + 'turning_arrow.svg': turning_arrow, RO + 'where_the_axes_land.svg': axes_landing, RO + 'book_turned_two_ways.svg': book_two_ways, RO + 'object_or_viewer.svg': two_views,
    RO + 'two_turns_one_line.svg': tusi, RO + 'turning_about_an_axis.svg': rodrigues, RO + 'spiral_from_small_steps.svg': spiral_out,
    HT + 'ball_ahead_of_robot.svg': ball_ahead, HT + 'chain_of_frames.svg': frame_chain, HT + 'small_angle_big_miss.svg': angle_lever, HT + 'arc_or_steps.svg': arc_steps,
    PR + 'joint_error_to_hand_error.svg': hand_cloud, PR + 'estimate_closing_in.svg': recursive,
    FK + 'walk_along_the_arm.svg': walk_the_arm, FK + 'two_angles_one_hand.svg': arm_traces, FK + 'reachable_ring.svg': reach_ring, FK + 'angles_add_up.svg': angles_add, FK + 'arm_on_a_turntable.svg': spatial_arm,
    FK + 'which_error_costs_most.svg': error_costs, FK + 'far_joint_first.svg': far_joint_first, FK + 'nearly_parallel_axes.svg': nearly_parallel, FK + 'before_and_after_calibration.svg': calibrated,
}


def same(a: str, b: str) -> bool:
    """Equal apart from tiny coordinate differences, since maths libraries round differently between computers."""
    num = r'-?\d+\.?\d*(?:e-?\d+)?'
    if re.sub(num, '#', a) != re.sub(num, '#', b):
        return False
    return all(abs(float(x) - float(y)) <= 2 for x, y in zip(re.findall(num, a), re.findall(num, b)))


def main(argv):
    stale = []
    files = {}
    for rel, draw in FIGURES.items():
        f = draw(); files[rel] = f.svg()
        if f.css:
            files[rel.replace('.svg', '.still.svg')] = f.svg(still=True)
    for rel, s in files.items():
        p = os.path.join(ROOT, rel)
        old = None
        if os.path.exists(p):
            with open(p, encoding='utf-8') as fh:
                old = fh.read()
        if old is None or not same(old, s):
            stale.append(rel)
            if '--check' not in argv:
                with open(p, 'w', encoding='utf-8') as fh:
                    fh.write(s)
    print(f'{len(files)} files for {len(FIGURES)} figures, {len(stale)} ' + ('out of date' if '--check' in argv else 'updated'))
    for r in stale if '--check' in argv else []: print('  ' + r)
    return 1 if stale and '--check' in argv else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
