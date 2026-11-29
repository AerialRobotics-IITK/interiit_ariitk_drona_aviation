#!/usr/bin/env python3
"""3D animation of the circular ring wave (circle_mode continuous), the same maths as circular_wave.cpp:

    X_i = Cx + R cos(phi(t) + theta0 + 2 pi/N (i-1))
    Y_i = Cy + R sin(phi(t) + theta0 + 2 pi/N (i-1))
    Z_i = z0 + A s(t) sin((N/2) phi(t) - phz (i-1))

phi(t): ring speed 0 -> omega over ramp_time (min jerk), constant omega, -> 0 over ramp_time, exactly ring_laps laps
(ring_profile.cpp); s(t) = omega(t) / omega. With --plain: phi = omega t, s = 1 (the bare equations, no ramps).
Defaults come from config/wave_parameters.yaml.

    python3 ring_wave_3d.py                        # 4 drones, R 1.0 m, live window
    python3 ring_wave_3d.py --n 4 --radius 1.5 --amp 0.5
    python3 ring_wave_3d.py --save ring.gif        # write a gif instead of a window (pillow)
    python3 ring_wave_3d.py --plain                # the equations without the speed ramps
"""
import argparse
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
YAML = os.path.join(HERE, "..", "config", "wave_parameters.yaml")


def wave_defaults():
    d = dict(ring_omega=math.pi / 6, ring_laps=2, ring_amplitude=0.15, z_phase_step=math.pi, ramp_time=2.0)
    try:
        import yaml
        with open(YAML) as f:
            w = yaml.safe_load(f)["swarm_control_node"]["ros__parameters"]["wave"]
        d.update({k: w[k] for k in d if k in w})
    except Exception as e:   # no yaml / no file: the built-in values
        print("(wave_parameters.yaml not read: %s; built-in defaults)" % e)
    return d


def min_jerk(tau):
    tau = np.clip(tau, 0.0, 1.0)
    return 10 * tau**3 - 15 * tau**4 + 6 * tau**5


def min_jerk_area(tau):   # integral of min_jerk from 0 to tau
    tau = np.clip(tau, 0.0, 1.0)
    return tau**4 * (2.5 - 3.0 * tau + tau**2)


def ring_angle(t, w, ramp, turn):
    """phi(t), omega(t) of constantSpeedRing (ring_profile.cpp), vectorised"""
    t = np.asarray(t, dtype=float)
    end = turn / w                        # the slow-down starts here
    phi = np.zeros_like(t)
    om = np.zeros_like(t)
    up = (t > 0) & (t < ramp)
    mid = (t >= ramp) & (t < end)
    down = (t >= end) & (t < end + ramp)
    done = t >= end + ramp
    phi[up] = w * ramp * min_jerk_area(t[up] / ramp)
    om[up] = w * min_jerk(t[up] / ramp)
    phi[mid] = w * (t[mid] - 0.5 * ramp)
    om[mid] = w
    u = t[down] - end
    phi[down] = w * (end - 0.5 * ramp) + w * (u - ramp * min_jerk_area(u / ramp))
    om[down] = w * (1.0 - min_jerk(u / ramp))
    phi[done] = turn
    return phi, om


def positions(t, n, R, A, z0, w, laps, phz, ramp, plain, theta0=0.0):
    """(len(t), n, 3) set points of every drone"""
    if plain:
        phi, s = w * np.asarray(t, float), np.ones_like(t, dtype=float)
    else:
        phi, om = ring_angle(t, w, ramp, 2 * math.pi * laps)
        s = om / w
    j = np.arange(n)
    th = phi[:, None] + theta0 + 2 * math.pi / n * j[None, :]
    x = R * np.cos(th)
    y = R * np.sin(th)
    z = z0 + A * s[:, None] * np.sin(0.5 * n * phi[:, None] - phz * j[None, :])
    return np.stack([x, y, z], axis=-1)


def main():
    d = wave_defaults()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=4, help="drones (default 4)")
    ap.add_argument("--radius", type=float, default=1.0, help="ring radius R, m (max 1.5)")
    ap.add_argument("--amp", type=float, default=d["ring_amplitude"], help="amplitude A, m (yaml ring_amplitude)")
    ap.add_argument("--z0", type=float, default=1.0, help="mean height, m")
    ap.add_argument("--omega", type=float, default=d["ring_omega"], help="ring speed, rad/s (yaml ring_omega)")
    ap.add_argument("--laps", type=int, default=d["ring_laps"], help="laps (yaml ring_laps)")
    ap.add_argument("--phz", type=float, default=d["z_phase_step"], help="z phase between neighbours, rad (yaml z_phase_step)")
    ap.add_argument("--ramp", type=float, default=d["ramp_time"], help="speed ramp, s (yaml ramp_time)")
    ap.add_argument("--plain", action="store_true", help="the bare equations: no speed / amplitude ramps")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--speedup", type=float, default=1.0, help="playback speed (2 = twice as fast)")
    ap.add_argument("--trail", type=float, default=3.0, help="trail length, s")
    ap.add_argument("--save", help="write the animation to this file (.gif) instead of opening a window")
    a = ap.parse_args()

    import matplotlib
    if a.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    n, R, A, w = a.n, a.radius, a.amp, a.omega
    wz = 0.5 * n * w
    T = 2 * math.pi * a.laps / w + (0.0 if a.plain else a.ramp)
    dt = a.speedup / a.fps
    t = np.arange(0.0, T + 1e-9, dt)
    P = positions(t, n, R, A, a.z0, w, a.laps, a.phz, a.ramp, a.plain)
    vxy = np.hypot(*np.gradient(P[..., :2], dt, axis=0).transpose(2, 0, 1)).max()
    vz = np.abs(np.gradient(P[..., 2], dt, axis=0)).max()

    fig = plt.figure(figsize=(9, 7.5))
    ax = fig.add_subplot(111, projection="3d")
    colours = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    ring = np.linspace(0, 2 * math.pi, 361)
    ax.plot(R * np.cos(ring), R * np.sin(ring), np.full_like(ring, a.z0), color="0.6", lw=0.8, ls=":")   # the ring at z0
    ax.plot(R * np.cos(ring), R * np.sin(ring), np.zeros_like(ring), color="0.8", lw=0.8)               # its shadow on the floor
    if abs(math.remainder(a.phz - math.pi, 2 * math.pi)) < 1e-3:
        # phz = pi: Z_i = z0 + A sin((N/2) theta_i), a track fixed in space that the drones ride round
        ax.plot(R * np.cos(ring), R * np.sin(ring), a.z0 + A * np.sin(0.5 * n * ring), color="0.35", lw=1.0, ls="--",
                label="fixed track z0 + A sin(N/2 theta)")
    dots, trails, stems, labels = [], [], [], []
    for i in range(n):
        c = colours[i % len(colours)]
        dots.append(ax.plot([], [], [], "o", ms=11, color=c, mec="k", label="drone i=%d" % (i + 1))[0])
        trails.append(ax.plot([], [], [], "-", lw=1.6, color=c, alpha=0.8)[0])
        stems.append(ax.plot([], [], [], "-", lw=0.8, color=c, alpha=0.5)[0])
        labels.append(ax.text(0, 0, 0, str(i + 1), fontsize=9, weight="bold"))
    m = R + 0.3
    ax.set_xlim(-m, m)
    ax.set_ylim(-m, m)
    ax.set_zlim(0, max(a.z0 + A + 0.3, 2.0))
    ax.set_box_aspect((1, 1, max(a.z0 + A + 0.3, 2.0) / (2 * m)))
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.legend(loc="upper left", fontsize=8)
    fig.suptitle("ring wave%s: N=%d, R=%.2f m, A=%.2f m, omega=%.3f rad/s (%.0f deg/s), omega_z=(N/2) omega=%.3f rad/s, phz=%.2f rad\n"
                 "peak speed xy %.3f m/s, z %.3f m/s, %d lap(s), %.1f s"
                 % (" (bare equations)" if a.plain else "", n, R, A, w, math.degrees(w), wz, a.phz, vxy, vz, a.laps, T), fontsize=9)
    clock = ax.text2D(0.02, 0.02, "", transform=ax.transAxes, family="monospace")
    k_trail = max(1, int(a.trail / dt))

    def draw(k):
        for i in range(n):
            x, y, z = P[k, i]
            dots[i].set_data_3d([x], [y], [z])
            lo = max(0, k - k_trail)
            trails[i].set_data_3d(P[lo:k + 1, i, 0], P[lo:k + 1, i, 1], P[lo:k + 1, i, 2])
            stems[i].set_data_3d([x, x], [y, y], [0, z])
            labels[i].set_position((x, y))
            labels[i].set_3d_properties(z + 0.12, None)
        clock.set_text("t = %5.1f s   z: %s" % (t[k], "  ".join("%.2f" % P[k, i, 2] for i in range(n))))
        return dots + trails + stems + labels + [clock]

    anim = FuncAnimation(fig, draw, frames=len(t), interval=1000.0 / a.fps, blit=False)
    if a.save:
        anim.save(a.save, writer=PillowWriter(fps=a.fps))
        print("wrote %s (%d frames, %.1f s of wave)" % (a.save, len(t), T))
    else:
        plt.show()


if __name__ == "__main__":
    main()
