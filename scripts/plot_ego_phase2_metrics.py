#!/usr/bin/env python3
"""Plot measured single-trial results; unavailable groups remain omitted."""
import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('metrics', type=Path)
    parser.add_argument('figure', type=Path)
    args = parser.parse_args()
    table = json.loads(args.metrics.read_text())
    rows = [(name, table[name]) for name in 'ABCDEFGH' if name in table and table[name]['result'] == 'settled']
    if not rows:
        raise SystemExit('no completed flight data')
    fig, axes = plt.subplots(1, 2, figsize=(8, 3.2), layout='constrained')
    names = [name for name, _ in rows]
    for ax, field, label in zip(axes, ('tracking_rmse_m', 'stable_arrival_s'),
                                ('Tracking RMSE (m)', 'Settled arrival (sim s)')):
        bars = ax.bar(names, [result[field] for _, result in rows], color='#227b7a')
        ax.bar_label(bars, fmt='%.2f', padding=3)
        ax.margins(y=0.18)
        ax.set_ylabel(label)
        ax.spines[['top', 'right']].set_visible(False)
    fig.suptitle('10 m straight flight | measured PX4 NED | one run per group')
    fig.savefig(args.figure, dpi=160)


if __name__ == '__main__':
    main()
