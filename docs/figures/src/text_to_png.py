#!/usr/bin/env python3
"""Текстовий вивід (тести, Т1) -> PNG у вигляді термінала: text_to_png.py вхід.txt вихід.png"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

import textwrap
lines = [w for s in open(sys.argv[1]).read().rstrip('\n').split('\n')
         for w in (textwrap.wrap(s, 100, subsequent_indent='    ') or [''])]
width = max(len(s) for s in lines)
fig = plt.figure(figsize=(0.075 * width + 0.4, 0.155 * len(lines) + 0.25))
fig.patch.set_facecolor('#1e1e1e')
fig.text(0.01, 0.99, '\n'.join(lines), family='DejaVu Sans Mono', fontsize=9, color='#e6e6e6',
         va='top', linespacing=1.25)
fig.savefig(sys.argv[2], dpi=200, facecolor=fig.get_facecolor())
