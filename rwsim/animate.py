"""Animation of the simulation: a top-down view of the platform and wheel
next to live plots of angle and wheel speed. Saves an animated GIF."""
import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon, Circle

DEG = math.pi / 180


def _square(angle, half=1.0):
    c, s = math.cos(angle), math.sin(angle)
    pts = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return [(c * x - s * y, s * x + c * y) for x, y in pts]


def animate(log, filename, fps=15, playback_speed=1.0, dpi=70, title=None):
    """log: the dict returned by simulate_closed_loop. Saves a GIF to filename."""
    t, theta, Omega = log["t"], log["theta"], log["Omega"]
    dt = t[1] - t[0]
    # Wheel's absolute angle = platform angle + its angle relative to the platform
    wheel_angle = theta + np.cumsum(Omega) * dt
    frame_step = max(1, int(round(playback_speed / (fps * dt))))
    frames = range(0, len(t), frame_step)
    rpm = Omega * 60 / (2 * math.pi)

    fig = plt.figure(figsize=(10, 4.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.4])
    ax_v = fig.add_subplot(gs[:, 0])
    ax_a = fig.add_subplot(gs[0, 1])
    ax_w = fig.add_subplot(gs[1, 1], sharex=ax_a)

    # Top-down view (angle measured counterclockwise, 0 = pointing up)
    ax_v.set_xlim(-1.6, 1.6)
    ax_v.set_ylim(-1.6, 1.6)
    ax_v.set_aspect("equal")
    ax_v.axis("off")
    ax_v.set_title("Top view")
    ax_v.plot([0, 0], [1.25, 1.55], color="grey", lw=1, ls=":")
    plate = Polygon(_square(0), closed=True, fc="tab:orange", alpha=0.25, ec="tab:orange")
    ax_v.add_patch(plate)
    pointer, = ax_v.plot([], [], color="tab:orange", lw=3)
    ax_v.add_patch(Circle((0, 0), 0.55, fill=False, ec="tab:blue", lw=2))
    spoke, = ax_v.plot([], [], color="tab:blue", lw=2)
    time_txt = ax_v.text(-1.55, -1.55, "", fontsize=9)

    ax_a.plot(t, log["ref"] / DEG, "--", color="grey", lw=1, label="reference")
    ax_a.plot(t, theta / DEG, color="tab:orange", label="platform")
    ax_a.set_ylabel("Angle (deg)")
    ax_a.legend(loc="lower right", fontsize=8)
    ax_w.plot(t, rpm, color="tab:blue")
    ax_w.set_ylabel("Wheel (rpm)")
    ax_w.set_xlabel("Time (s)")
    cur_a = ax_a.axvline(0, color="k", lw=0.8)
    cur_w = ax_w.axvline(0, color="k", lw=0.8)
    if title:
        fig.suptitle(title)
    fig.tight_layout()

    def draw(k):
        a = theta[k] + math.pi / 2  # draw 0 deg as "up"
        plate.set_xy(_square(theta[k]))
        pointer.set_data([0, 1.25 * math.cos(a)], [0, 1.25 * math.sin(a)])
        w = wheel_angle[k]
        spoke.set_data([-0.55 * math.cos(w), 0.55 * math.cos(w)],
                       [-0.55 * math.sin(w), 0.55 * math.sin(w)])
        time_txt.set_text(f"t = {t[k]:4.1f} s   wheel {rpm[k]:5.0f} rpm")
        cur_a.set_xdata([t[k], t[k]])
        cur_w.set_xdata([t[k], t[k]])
        return plate, pointer, spoke, time_txt, cur_a, cur_w

    anim = FuncAnimation(fig, draw, frames=frames, blit=False)
    anim.save(filename, writer=PillowWriter(fps=fps), dpi=dpi)
    plt.close(fig)
