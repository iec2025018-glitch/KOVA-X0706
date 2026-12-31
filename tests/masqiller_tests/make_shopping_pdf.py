#!/usr/bin/env python3
"""docs/SHOPPING_LIST.md -> docs/SHOPPING_LIST.pdf (matplotlib only; replaces the lost scratchpad builder)."""
import os, re, sys, textwrap
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

R = os.path.expanduser('~/KOVA-X0706/docs/SHOPPING_LIST')
W, H, M = 11.69, 8.27, 0.45      # A4 landscape, inches
clean = lambda t: re.sub(r'\*\*|`|(?<!\w)\*(?!\s)|(?<!\s)\*(?!\w)', '', t)


def blocks(md):
    table = []
    for line in md.split('\n'):
        if line.startswith('|'):
            cells = [clean(c.strip()) for c in line.strip().strip('|').split('|')]
            if not all(set(c) <= set('-: ') for c in cells):
                table.append(cells)
            continue
        if table:
            yield 'table', table
            table = []
        if line.strip():
            yield 'text', line
    if table:
        yield 'table', table


def main():
    with PdfPages(R + '.pdf') as pdf:
        fig, y = None, 0.0

        def page():
            nonlocal fig, y
            if fig is not None:
                pdf.savefig(fig); plt.close(fig)
            fig = plt.figure(figsize=(W, H)); y = H - M

        def put(x, text, size, bold=False):
            fig.text(x / W, y / H, text.replace('$', r'\$'), fontsize=size, va='top', weight='bold' if bold else 'normal')

        page()
        for kind, data in blocks(open(R + '.md').read()):
            if kind == 'text':
                head = data.startswith('#')
                size = 13 if head else 9
                lines = textwrap.wrap(clean(data.lstrip('# ')), 90 if head else 150) or ['']
                if y - len(lines) * size * 1.5 / 72 - (0.8 if head else 0) < M:
                    page()
                y -= 0.08 if head else 0.02
                for ln in lines:
                    put(M, ln, size, head); y -= size * 1.5 / 72
                continue
            n = len(data[0])
            longest = [min(60, max(len(r[i]) for r in data if i < len(r))) for i in range(n)]
            tot = sum(max(4, v) for v in longest)
            widths = [(W - 2 * M) * max(4, v) / tot for v in longest]
            for k, row in enumerate(data):
                cells = [textwrap.wrap(c, max(4, int(widths[i] * 15.5))) or [''] for i, c in enumerate(row[:n])]
                h = max(len(c) for c in cells) * 0.155 + 0.06
                if y - h < M:
                    page()
                x = M
                for i, c in enumerate(cells):
                    fig.text((x + 0.03) / W, (y - 0.03) / H, '\n'.join(c).replace('$', r'\$'), fontsize=7.5, va='top',
                             linespacing=1.3, weight='bold' if k == 0 else 'normal')
                    x += widths[i]
                y -= h
                fig.add_artist(plt.Line2D([M / W, (W - M) / W], [y / H, y / H], lw=0.4, color='0.6'))
            y -= 0.1
        pdf.savefig(fig); plt.close(fig)
        print('pages', pdf.get_pagecount())


main()
