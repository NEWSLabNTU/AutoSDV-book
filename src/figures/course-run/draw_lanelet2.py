#!/usr/bin/env python3
"""The course's lanelet2 map over its point cloud: lanelets by speed limit, stop lines,
the box, start and goal.   draw_lanelet2.py MAP_DIR OUT.png"""
import re
import sys
import xml.etree.ElementTree as ET

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import FancyArrow, Polygon, Rectangle  # noqa: E402

M, OUT = sys.argv[1].rstrip('/') + '/', sys.argv[2]
r = ET.parse(M + 'lanelet2_map.osm').getroot()


def tags(e):
    return {t.get('k'): t.get('v') for t in e.iter('tag')}


N = {n.get('id'): (float(tags(n)['local_x']), float(tags(n)['local_y']))
     for n in r.iter('node') if 'local_x' in tags(n)}
W = {w.get('id'): np.array([N[x.get('ref')] for x in w.iter('nd')]) for w in r.iter('way')}
WT = {w.get('id'): tags(w) for w in r.iter('way')}
b = open(M + 'pointcloud_map.pcd', 'rb').read()
i = b.index(b'DATA')
j = b.index(b'\n', i) + 1
n = int(re.search(rb'POINTS (\d+)', b[:i]).group(1))
p = np.frombuffer(b[j:j + n * 16], dtype=np.float32).reshape(n, 4)
z0 = np.median(p[:, 2])
band = p[(p[:, 2] > z0 - 0.3) & (p[:, 2] < z0 + 1.5)]

fig, ax = plt.subplots(figsize=(9, 7.6), dpi=140)
ax.scatter(band[:, 0], band[:, 1], s=0.04, c='#cfcfcf', lw=0, rasterized=True)
col = {'slow': '#7E57C2', 'normal': '#26A69A', 'bump': '#FFCA28', 'fast': '#FB8C00'}


def cat(v):
    v = float(v)
    return 'slow' if v <= 2 else ('fast' if v >= 10 else ('bump' if v > 3.2 else 'normal'))


cent = {}
for rel in r.iter('relation'):
    t = tags(rel)
    if t.get('type') != 'lanelet':
        continue
    m = {x.get('role'): x.get('ref') for x in rel.iter('member') if x.get('type') == 'way'}
    L, R = W[m['left']], W[m['right']]
    ax.add_patch(Polygon(np.vstack([L, R[::-1]]), closed=True, fc=col[cat(t.get('speed_limit', '3'))],
                         ec='#37474F', lw=0.5, alpha=0.85, zorder=3))
    cent[rel.get('id')] = np.vstack([L, R]).mean(0)
for wid, t in WT.items():
    if t.get('type') == 'stop_line':
        ax.plot(W[wid][:, 0], W[wid][:, 1], c='#E53935', lw=3, zorder=5, solid_capstyle='butt')
ax.add_patch(Rectangle((-20.99, 13.92), 0.3, 0.3, fc='#6D4C41', ec='black', lw=0.8, zorder=6))
ax.add_patch(FancyArrow(1.6, 0.11, -2.2, 0.1, width=0.25, head_width=0.8, head_length=0.8,
                        fc='black', ec='black', zorder=7))
ax.plot(6.38, 24.87, '*', ms=14, c='black', zorder=7)


def lab(xy, txt, dx, dy):
    ax.annotate(txt, xy, xytext=(xy[0] + dx, xy[1] + dy), fontsize=9.5,
                arrowprops=dict(arrowstyle='-', color='#455A64', lw=0.8),
                bbox=dict(boxstyle='round,pad=0.3', fc='white', ec='#90A4AE', lw=0.6), zorder=8)


lab((0.55, 0.16), 'start, heading west', 3, 4)
lab((6.38, 24.87), 'goal', 0.5, -5)
lab(cent['677'], '1  parking bay (lanelet 677):\n    stop line, wait', 2.5, -7)
lab((-16.16, 3.2), 'second stop line (709)', 2, 4.5)
lab(cent['729'], '2  U-turn bulb (729)', 4, -1.5)
lab((-20.84, 14.07), '3  box on 773', 4, 0)
lab(cent['339'], '4a bump (339)', -1, -5)
lab(cent['380'], '4b fast straight (380)', -2, -6)
h = [Polygon([[0, 0]], fc=col[k], ec='#37474F', lw=0.5, label=l)
     for k, l in (('slow', '2 km/h'), ('normal', '3 km/h'), ('bump', '3.6 km/h'), ('fast', '10.8 km/h'))]
h += [Line2D([0], [0], c='#E53935', lw=3, label='stop line'),
      Rectangle((0, 0), 1, 1, fc='#6D4C41', ec='black', label='box (0.3 m)')]
ax.legend(handles=h, loc='center right', fontsize=9, title='lanelet speed limit', title_fontsize=9)
ax.set_xlim(-28, 16)
ax.set_ylim(-11.5, 30)
ax.set_aspect('equal')
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
ax.set_title('The course in lanelet2: one route, 14 lanelets, about 100 m', fontsize=11)
for s in ('top', 'right'):
    ax.spines[s].set_visible(False)
fig.tight_layout()
fig.savefig(OUT)
