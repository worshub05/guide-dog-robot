"""Plot one foot's path over a gait cycle: python3 scripts/plot_foot_path.py [out.png]"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from robo_dog.gait import foot_offset

L, H = 0.10, 0.05
fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
for duty, colour, label in ((0.75, '#1f6f8b', 'crawl, duty 0.75'), (0.5, '#e07a1f', 'trot, duty 0.5')):
    ps = [i / 1000 for i in range(1001)]
    xs = [foot_offset(p, L, H, duty)[0] * 100 for p in ps]
    zs = [foot_offset(p, L, H, duty)[1] * 100 for p in ps]
    axes[0].plot(xs, zs, color=colour, label=label)
    axes[1].plot(ps, xs, color=colour, label=label)
    axes[2].plot(ps, zs, color=colour, label=label)
    axes[1].axvline(duty, color=colour, ls=':', lw=1)
axes[0].set_title('Foot path in the leg frame')
axes[0].set_xlabel('forward (cm)'); axes[0].set_ylabel('height above ground (cm)')
axes[0].annotate('stance: on the ground,\nmoving backward', (0, 0.05), xytext=(-1.9, 1.3), fontsize=8,
                 arrowprops=dict(arrowstyle='->', color='gray'))
axes[0].annotate('swing: lifted, moving forward', (0, 5.05), xytext=(-2.6, 5.7), fontsize=8,
                 arrowprops=dict(arrowstyle='->', color='gray'))
axes[1].set_title('Forward position over the cycle'); axes[1].set_xlabel('phase'); axes[1].set_ylabel('dx (cm)')
axes[2].set_title('Height over the cycle'); axes[2].set_xlabel('phase'); axes[2].set_ylabel('dz (cm)')
for a in axes:
    a.grid(alpha=0.3)
axes[0].legend(loc='upper right', fontsize=8)
axes[0].set_ylim(-0.5, 7)
fig.tight_layout()
out = sys.argv[1] if len(sys.argv) > 1 else 'docs/day05_foot_path.png'
fig.savefig(out, dpi=130)
print('saved', out)
