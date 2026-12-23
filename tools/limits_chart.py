#!/usr/bin/env python3
# draws docs/images/limits-light.svg and limits-dark.svg from results/limits.csv, one small chart per thing made worse.
# run it from the repo folder: python3 tools/limits_chart.py
import csv
import math

rows = list(csv.DictReader(open('results/limits.csv')))

# colors for a light page and a dark one
THEMES = {
    'light': dict(bg='#ffffff', ink='#191919', muted='#666666', grid='#e4e4e4', line='#257de0'),
    'dark': dict(bg='#0d1117', ink='#efefef', muted='#9c9c9c', grid='#2b3138', line='#338ced'),
}

# sweep, title, the level everything starts from, axis kind, tick labels, and something real to mark on it
PANELS = [
    ('breeze', 'Steady wind, m/s', 0, 'linear', [0, 10, 20, 30, 40, 50], (17.2, 'gale')),
    ('gusts', 'Gusts, m/s', 0, 'linear', [0, 5, 10, 15, 20], None),
    ('gps', 'GPS error, m', 0.0093, 'log', [0.01, 0.1, 1], (2.12, 'everyday GPS')),
    ('lidar_noise', 'Lidar noise, m', 0.03, 'log', [0.03, 0.1, 0.3, 1], None),
    ('lidar_range', 'How far the lidar sees, m (one unknown box)', None, 'reversed', [6, 5, 4, 3, 2, 1], None),
    ('boxes', 'Unknown boxes on the path', 0, 'boxes', [0, 1, 2, 4, 8, 16, 32], None),
    ('payload', 'Extra weight, kg', 0, 'linear', [0, 0.2, 0.4, 0.6, 0.8], (0.83, 'its own lidar')),
    ('weak_rotor', 'Thrust lost on one rotor, %', 0, 'linear', [0, 10, 20, 30, 40, 50], None),
]

# sizes in pixels: two charts across
W, COLS, PW, PH, LEFT, TOP, GAPX, GAPY = 860, 2, 350, 100, 52, 74, 60, 76


def points(name, start):
    # the shared starting flights first, then every level of this sweep
    out = []
    if start is not None:
        out += [(start, r) for r in rows if r['sweep'] == 'normal']
    scale = 100 if name == 'weak_rotor' else 1
    out += [(float(r['level']) * scale, r) for r in rows if r['sweep'] == name]
    return [(x, 100 * int(r['success']) / int(r['flights']), 100 * float(r['low95']), 100 * float(r['high95'])) for x, r in out]


def place(kind, x):
    # where a level sits before it gets stretched to the chart's width
    if kind == 'log':
        return math.log10(x)
    if kind == 'boxes':
        return 0 if x == 0 else 1 + math.log2(x)
    return -x if kind == 'reversed' else x


def draw(theme):
    c = THEMES[theme]
    height = TOP + math.ceil(len(PANELS) / COLS) * (PH + GAPY) - 22
    n = rows[0]['flights']
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {height}" width="{W}" height="{height}" role="img" '
        f'aria-label="Share of flights that reach the goal as eight things get worse one at a time. The numbers are in results/limits.md" '
        f'font-family="-apple-system, Segoe UI, Helvetica, Arial, sans-serif" font-size="12">',
        f'<rect width="{W}" height="{height}" rx="8" fill="{c["bg"]}"/>',
        f'<text x="16" y="28" font-size="16" font-weight="600" fill="{c["ink"]}">Flights that reach the goal, one thing made worse at a time</text>',
        f'<text x="16" y="47" fill="{c["muted"]}">Percent of {n} flights per dot over the same {n} cities. The band is the 95% interval.</text>',
    ]
    for i, (name, title, start, kind, ticks, real) in enumerate(PANELS):
        x0 = LEFT + (i % COLS) * (PW + GAPX)
        y0 = TOP + (i // COLS) * (PH + GAPY) + 14
        pts = points(name, start)
        if not pts:
            continue
        # stretches the axis over the levels, the ticks and the real thing
        spots = [place(kind, p[0]) for p in pts] + [place(kind, t) for t in ticks] + ([place(kind, real[0])] if real else [])
        lo, hi = min(spots), max(spots)
        X = lambda v: x0 + (place(kind, v) - lo) / (hi - lo) * PW
        Y = lambda v: y0 + PH - v / 100 * PH
        out.append(f'<text x="{x0}" y="{y0 - 10}" font-weight="600" fill="{c["ink"]}">{title}</text>')
        # lines at 0, 50 and 100 percent
        for v in (0, 50, 100):
            out.append(f'<path d="M{x0} {Y(v):.1f}H{x0 + PW}" stroke="{c["grid"]}"/>')
            out.append(f'<text x="{x0 - 8}" y="{Y(v) + 4:.1f}" text-anchor="end" fill="{c["muted"]}">{v}{"%" if v == 100 else ""}</text>')
        for t in ticks:
            out.append(f'<text x="{X(t):.1f}" y="{y0 + PH + 18}" text-anchor="middle" fill="{c["muted"]}">{t:g}</text>')
        # the real thing, dashed with its name next to it, up top when the line has already dropped by then
        if real:
            out.append(f'<path d="M{X(real[0]):.1f} {y0}V{y0 + PH}" stroke="{c["muted"]}" stroke-width="1.5" stroke-dasharray="6 4"/>')
            y = y0 + 14 if pts[-1][1] < 10 and real[0] >= pts[-1][0] else y0 + PH - 8
            out.append(f'<text x="{X(real[0]) - 6:.1f}" y="{y}" text-anchor="end" fill="{c["muted"]}">{real[1]}, {real[0]:g}</text>')
        # the interval as a wash, then the line and its dots
        band = [(X(p[0]), Y(p[3])) for p in pts] + [(X(p[0]), Y(p[2])) for p in reversed(pts)]
        out.append(f'<path d="M{"L".join(f"{x:.1f} {y:.1f}" for x, y in band)}Z" fill="{c["line"]}" opacity="0.18"/>')
        out.append(f'<path d="M{"L".join(f"{X(p[0]):.1f} {Y(p[1]):.1f}" for p in pts)}" fill="none" stroke="{c["line"]}" stroke-width="2" stroke-linejoin="round"/>')
        for p in pts:
            out.append(f'<circle cx="{X(p[0]):.1f}" cy="{Y(p[1]):.1f}" r="4" fill="{c["line"]}" stroke="{c["bg"]}" stroke-width="2"/>')
    out.append('</svg>\n')
    open(f'docs/images/limits-{theme}.svg', 'w').write('\n'.join(out))


for theme in THEMES:
    draw(theme)
