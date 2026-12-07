"""
render_assets.py - Gera as imagens do README (sem ROS, sem GPU): mapa brutalista em 3D, vista de cima com
as trajetorias do enxame e um GIF do voo em grade.

    pip install matplotlib pillow
    DRONE_MAP=brutalista python3 tools/render_assets.py
Saida: assets/mapa_brutalista.png  assets/enxame_grade.png  assets/enxame_grade.gif
"""
import math
import os
import sys

os.environ.setdefault("DRONE_MAP", "brutalista")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                    # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter       # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection            # noqa: E402

import scene_config as cfg                                         # noqa: E402
from planner3d import Box, Sphere                                  # noqa: E402
from swarm import SwarmMission                                     # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets")
COL = ["#e4572e", "#29a3d9", "#6fcf4a", "#f2c12e", "#a45ee0", "#ee8fc4"]
BG, FG = "#101418", "#e8e8e8"


def box_faces(lo, hi):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    idx = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (0, 3, 7, 4)]
    return [[v[i] for i in f] for f in idx]


def draw_map(ax):
    lo, hi = cfg.BOUNDS_MIN, cfg.BOUNDS_MAX
    ax.add_collection3d(Poly3DCollection([[(lo[0], lo[1], 0), (hi[0], lo[1], 0), (hi[0], hi[1], 0), (lo[0], hi[1], 0)]],
                                         facecolor="#23282e", edgecolor="#3a424a", alpha=1.0))
    faces, cols = [], []
    shade = (1.0, 0.82, 0.68, 0.9, 0.75, 0.6)                 # topo, base, 4 lados: luz de cima
    for i, (_, o) in enumerate(cfg.OBSTACLES):
        if isinstance(o, Box):
            g = 0.30 + 0.45 * min(o.hi[2] / hi[2], 1.0) + 0.04 * (((i * 37) % 7) / 6.0 - 0.5)
            for f, sh in zip(box_faces(o.lo, o.hi), shade):
                faces.append(f)
                cols.append((g * sh, g * sh * .98, g * sh * .94))
        elif isinstance(o, Sphere):
            ax.scatter(*[[c] for c in o.center], s=120, color="#c9a36b")
    ax.add_collection3d(Poly3DCollection(faces, facecolors=cols, edgecolors=(0.1, 0.1, 0.1), linewidths=0.25))
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(0, hi[2])
    ax.set_box_aspect((hi[0] - lo[0], hi[1] - lo[1], (hi[2] - lo[2]) * 1.3))
    ax.set_facecolor(BG)
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.set_pane_color((0.06, 0.08, 0.1, 1.0)); a.label.set_color(FG); a.set_tick_params(colors=FG)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
    ax.grid(False)


def fly(n, goal, tmax=60.0, dt=1 / 30):
    m = SwarmMission(n=n, seed=1, throw=False, live=True, hold=True)
    m.set_formation(goal, cols=2)
    frames = []
    while m.t < tmax:
        for _ in range(2):
            m.step(dt / 2)
        frames.append([tuple(a.drone.pos) for a in m.agents])
        if m.pending is None and m.agents[1].mode == "trail" and all(a.arrived for a in m.agents):
            break
    return frames, m


def pick_goal(n):
    """Procura um destino onde a grade abre bem e ninguem se encosta (so para a imagem ficar boa)."""
    best = None
    for g in ((17, 17, 5.0), (17, 13, 5.0), (14, 17, 6.0), (10, 17, 6.0), (17, 6, 6.0), (13, 14, 6.0),
              (6, 17, 6.0), (4, 16, 5.0)):
        try:
            frames, m = fly(n, g, tmax=60.0)
        except ValueError:
            continue
        ok = m.pending is None and all(a.arrived for a in m.agents)
        dmin = min(math.dist(f[i], f[j]) for f in frames for i in range(n) for j in range(i + 1, n))
        score = (ok, dmin > 0.7, round(m.form_w, 1), dmin)
        print(f"  destino {g}: chegou={ok} menor_dist={dmin:.2f} abertura_final={m.form_w:.2f}")
        if best is None or score > best[0]:
            best = (score, g, frames, m)
    return best[1], best[2], best[3]


def main():
    os.makedirs(OUT, exist_ok=True)
    n = 4
    goal, frames, m = pick_goal(n)
    print("destino escolhido:", goal)
    # 1) mapa
    fig = plt.figure(figsize=(9, 7), facecolor=BG)
    ax = fig.add_subplot(111, projection="3d")
    draw_map(ax)
    ax.view_init(elev=28, azim=-52)
    ax.set_title("Mapa brutalista - espinhos de chao, teto, colunas e muro com porta", color=FG, fontsize=11)
    fig.savefig(os.path.join(OUT, "mapa_brutalista.png"), dpi=140, facecolor=BG, bbox_inches="tight")
    plt.close(fig)

    # 2) trajetorias vistas de cima
    fig, ax = plt.subplots(figsize=(7, 7), facecolor=BG)
    ax.set_facecolor("#1a1f24")
    for _, o in cfg.OBSTACLES:
        if isinstance(o, Box):
            g = 0.30 + 0.45 * min(o.hi[2] / cfg.BOUNDS_MAX[2], 1.0)
            ax.add_patch(plt.Rectangle((o.lo[0], o.lo[1]), o.hi[0] - o.lo[0], o.hi[1] - o.lo[1],
                                       facecolor=(g, g, g), edgecolor="#111", lw=0.3, alpha=0.85))
    for i in range(n):
        xs = [f[i][0] for f in frames]; ys = [f[i][1] for f in frames]
        ax.plot(xs, ys, color=COL[i], lw=1.8, label=f"D{i}" + (" (lider)" if i == 0 else ""))
        ax.scatter([xs[-1]], [ys[-1]], color=COL[i], s=45, zorder=5)
    ax.set_xlim(cfg.BOUNDS_MIN[0], cfg.BOUNDS_MAX[0]); ax.set_ylim(cfg.BOUNDS_MIN[1], cfg.BOUNDS_MAX[1])
    ax.set_aspect("equal"); ax.tick_params(colors=FG)
    for sp in ax.spines.values():
        sp.set_color("#3a424a")
    ax.set_title(f"{n} drones em grade 2x2 (vista de cima, {len(frames) / 30:.0f} s)", color=FG, fontsize=11)
    ax.legend(facecolor="#1a1f24", edgecolor="#3a424a", labelcolor=FG, loc="lower right")
    fig.savefig(os.path.join(OUT, "enxame_grade.png"), dpi=140, facecolor=BG, bbox_inches="tight")
    plt.close(fig)

    # 3) GIF
    step = 2
    fig = plt.figure(figsize=(6.4, 5.2), facecolor=BG)
    ax = fig.add_subplot(111, projection="3d")
    draw_map(ax)
    ax.set_xlabel(""); ax.set_ylabel(""); ax.set_zlabel("")
    pts = [ax.plot([], [], [], "o", color=COL[i], ms=7)[0] for i in range(n)]
    trl = [ax.plot([], [], [], "-", color=COL[i], lw=1.2, alpha=0.8)[0] for i in range(n)]

    def upd(k):
        k *= step
        for i in range(n):
            x, y, z = zip(*[f[i] for f in frames[:k + 1]])
            trl[i].set_data(x, y); trl[i].set_3d_properties(z)
            pts[i].set_data([x[-1]], [y[-1]]); pts[i].set_3d_properties([z[-1]])
        ax.view_init(elev=30, azim=-60 + 0.15 * k)
        return pts + trl

    anim = FuncAnimation(fig, upd, frames=len(frames) // step, blit=False)
    anim.save(os.path.join(OUT, "enxame_grade.gif"), writer=PillowWriter(fps=15), dpi=70, savefig_kwargs={"facecolor": BG})
    plt.close(fig)
    d = min(math.dist(a[i], a[j]) for a in frames for i in range(n) for j in range(i + 1, n))
    print(f"ok: {len(frames)} quadros, menor distancia entre drones {d:.2f} m")


if __name__ == "__main__":
    main()
