import argparse
import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from main import load_configuration

plt.rcParams.update({"font.family": "Times New Roman", "font.size": 8})
STYLE = {"machine": dict(fc="0.80", ec="0.30", lw=0.6), "port": dict(fc="0.95", ec="0.30", lw=0.5),
         "waiting": dict(fc="none", ec="0.55", lw=0.6, ls=(0, (3, 2)))}


def box(ax, item, **style):
    p, b = item["position"], item["boundingBox"]
    ax.add_patch(Rectangle((p["x"] - b["width"] / 2, p["y"] - b["height"] / 2), b["width"], b["height"], **style))
    return p["y"] + b["height"] / 2


def layout(ax, configuration):
    for area in configuration.getConfiguration("watingAreaInfo") or []:
        box(ax, area, **STYLE["waiting"])
    for eq in configuration.getConfiguration("equipmentInfo"):
        top = box(ax, eq["workPosition"], **STYLE["machine"])
        for port in ("inputPort", "outputPort"):
            if eq.get(port):
                top = max(top, box(ax, eq[port], **STYLE["port"]))
        ax.text(eq["workPosition"]["position"]["x"], top + 1.0, eq["equipmentID"], ha="center", va="bottom", fontsize=7)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    handles = [Rectangle((0, 0), 1, 1, **STYLE["machine"]), Rectangle((0, 0), 1, 1, **STYLE["port"]),
               Rectangle((0, 0), 1, 1, **STYLE["waiting"]),
               Line2D([], [], ls="none", marker="o", ms=5, mfc="white", mec="black", mew=0.8),
               Line2D([], [], color="0.45", lw=0.7)]
    ax.legend(handles, ["Machine", "Port", "Waiting area", "AMR", "Trajectory"], ncol=5, loc="lower center",
              bbox_to_anchor=(0.5, 1.0), frameon=False, handlelength=1.6, columnspacing=1.4)


def frame(ax, trajectory, time, trail):
    artists = []
    for k, (_, g) in enumerate(trajectory.groupby("vehicle", sort=True)):
        past = g[g.time <= time]
        if past.empty:
            continue
        recent = past[past.time >= time - trail]
        artists += ax.plot(recent.x, recent.y, color="0.45", lw=0.7, zorder=3)
        x, y, yaw = past.iloc[-1][["x", "y", "yaw"]]
        artists += ax.plot([x, x + 4.0 * np.cos(yaw)], [y, y + 4.0 * np.sin(yaw)], color="black", lw=0.8, zorder=4)
        artists += ax.plot(x, y, marker="o", ms=5, mfc="white", mec="black", mew=0.8, zorder=5)
        artists.append(ax.annotate(str(k + 1), (x, y), xytext=(3.5, 3.5), textcoords="offset points", fontsize=6.5,
                                   zorder=6))
    return artists


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Draw the operation-level layout and the AMR trajectories.")
    parser.add_argument("trajectory", help="CSV written by the data collector (trajectoryFile in setup.json)")
    parser.add_argument("--time", type=float, help="snapshot time; omit to animate")
    parser.add_argument("--trail", type=float, default=30.0, help="length of the drawn trail in seconds")
    parser.add_argument("--out", help="output file (png, pdf, gif or mp4)")
    args = parser.parse_args()
    configuration = load_configuration()
    trajectory = pd.read_csv(args.trajectory)
    fig, ax = plt.subplots(figsize=(6.5, 3.0))
    layout(ax, configuration)
    ax.autoscale_view()
    if args.time is not None:
        frame(ax, trajectory, args.time, args.trail)
        fig.savefig(args.out, dpi=600, bbox_inches="tight") if args.out else plt.show()
    else:
        drawn = []

        def update(t):
            for artist in drawn:
                artist.remove()
            drawn[:] = frame(ax, trajectory, t, args.trail)
            ax.set_title(f"t = {t:.0f} s")
            return drawn

        animation = FuncAnimation(fig, update, frames=np.arange(0.0, trajectory.time.max(), 1.0), interval=50)
        animation.save(args.out, fps=20) if args.out else plt.show()
