#!/usr/bin/env python3
"""
Minimal ArduPilot-JSON physics backend for MagisV2 SITL tests.

A rigid-body quadcopter (Pluto X class) stepped in lockstep with
`magis_sitl --sim json`. One physics step per received servo packet; the reply
is the JSON state ArduPilot SITL backends send (body FRD, world NED, SI units).

This is a test fixture, not a flight-accurate model: mass, inertia and thrust
are rough Pluto X numbers. The Gazebo plugin replaces it for real simulation.

Motor layout follows the firmware quad-X mixer (flight/mixer.cpp):
  index 0 REAR_R, 1 FRONT_R, 2 REAR_L, 3 FRONT_L
  reaction torque direction (+1 = +z, CCW from above) = -(mixer yaw column), because
  the mixer applies -yaw_motor_direction * axisPID[YAW] * yaw (yaw_motor_direction = 1)

Examples:
  tools/json_physics.py                       # instance 0, udp 9002, real time
  tools/json_physics.py --hold 20,0,0         # test stand: rolled 20 deg right
  tools/json_physics.py --speed 0 --log t.csv # as fast as possible, log truth
"""
import argparse
import json
import math
import socket
import struct
import sys
import time

GRAVITY = 9.80665
SERVO_MAGIC = 18458
SERVO_FMT = "<HHI16H"
SERVO_SIZE = struct.calcsize(SERVO_FMT)

# ---- airframe (rough Pluto X numbers) --------------------------------------
MASS = 0.060                      # kg
INERTIA = (3.0e-5, 3.0e-5, 6.0e-5)  # kg m^2, body FLU
ARM = 0.045                       # m, |x| = |y| of each motor from the centre
THRUST_MAX = 0.59                 # N per motor at full command (hover at ~1500 us, see SITL-Plan)
TORQUE_PER_THRUST = 0.01          # m, yaw reaction torque / thrust
MOTOR_TAU = 0.03                  # s, spin-up time constant
LIN_DRAG = 0.05                   # N per m/s
ANG_DRAG = 2.0e-5                 # N m per rad/s

# FLU positions and yaw directions, mixer order
MOTORS = [
    ((-ARM, -ARM), +1),  # 0 REAR_R   prop CW
    ((+ARM, -ARM), -1),  # 1 FRONT_R  prop CCW
    ((-ARM, +ARM), -1),  # 2 REAR_L   prop CCW
    ((+ARM, +ARM), +1),  # 3 FRONT_L  prop CW
]


# ---- small vector / quaternion helpers -------------------------------------
def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def qnorm(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def qrot(q, v):
    """Rotate v by q (body -> world)."""
    w, x, y, z = q
    r = qmul(qmul(q, (0.0, v[0], v[1], v[2])), (w, -x, -y, -z))
    return (r[1], r[2], r[3])


def qrot_inv(q, v):
    w, x, y, z = q
    return qrot((w, -x, -y, -z), v)


def mat_to_quat(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return qnorm((0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s))
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return qnorm(((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s))
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return qnorm(((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s))
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return qnorm(((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s))


def quat_to_mat(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


# ENU <-> NED (world) and FLU <-> FRD (body); both are their own inverse.
T_ENU_NED = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
F_FLU_FRD = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]


def q_ned_frd_from_q_enu_flu(q):
    return mat_to_quat(matmul(matmul(T_ENU_NED, quat_to_mat(q)), F_FLU_FRD))


def q_enu_flu_from_euler_ned(roll, pitch, yaw):
    """Aerospace ZYX Euler (roll right +, pitch nose-up +, yaw clockwise from north +)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    r_ned_frd = [[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                 [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                 [-sp, sr * cp, cr * cp]]
    return mat_to_quat(matmul(matmul(T_ENU_NED, r_ned_frd), F_FLU_FRD))


def euler_ned_from_q_enu_flu(q):
    m = matmul(matmul(T_ENU_NED, quat_to_mat(q)), F_FLU_FRD)
    roll = math.atan2(m[2][1], m[2][2])
    pitch = -math.asin(max(-1.0, min(1.0, m[2][0])))
    yaw = math.atan2(m[1][0], m[0][0])
    return roll, pitch, yaw


# ---- vehicle -----------------------------------------------------------------
class Quad:
    def __init__(self, hold=None):
        self.hold = hold
        self.reset()

    def reset(self):
        self.t = 0.0
        self.pos = [0.0, 0.0, 0.0]          # ENU, m
        self.vel = [0.0, 0.0, 0.0]          # ENU, m/s
        self.q = q_enu_flu_from_euler_ned(0.0, 0.0, 0.0)   # body FLU -> world ENU, facing north
        self.w = [0.0, 0.0, 0.0]            # body FLU, rad/s
        self.motor = [0.0] * 4              # normalized 0..1 (after spin-up lag)
        self.f_body = (0.0, 0.0, GRAVITY)   # specific force, FLU
        self.on_ground = True
        if self.hold:
            self.q = q_enu_flu_from_euler_ned(*self.hold)
            self.f_body = qrot_inv(self.q, (0.0, 0.0, GRAVITY))

    def step(self, pwm, dt):
        self.t += dt
        if self.hold:   # test stand: attitude and position fixed
            return

        # motors: first-order lag on normalized command, thrust ~ u^2
        thrust = []
        for i in range(4):
            cmd = min(max((pwm[i] - 1000) / 1000.0, 0.0), 1.0) if pwm[i] >= 1000 else 0.0
            self.motor[i] += (cmd - self.motor[i]) * min(dt / MOTOR_TAU, 1.0)
            thrust.append(THRUST_MAX * self.motor[i] ** 2)

        total = sum(thrust)
        tx = sum(MOTORS[i][0][1] * thrust[i] for i in range(4))           # y * T
        ty = sum(-MOTORS[i][0][0] * thrust[i] for i in range(4))          # -x * T
        tz = sum(MOTORS[i][1] * TORQUE_PER_THRUST * thrust[i] for i in range(4))
        torque = (tx - ANG_DRAG * self.w[0], ty - ANG_DRAG * self.w[1], tz - ANG_DRAG * self.w[2])

        # rotational dynamics (Euler's equations, diagonal inertia)
        ix, iy, iz = INERTIA
        wx, wy, wz = self.w
        dwx = (torque[0] - (iz - iy) * wy * wz) / ix
        dwy = (torque[1] - (ix - iz) * wz * wx) / iy
        dwz = (torque[2] - (iy - ix) * wx * wy) / iz
        self.w = [wx + dwx * dt, wy + dwy * dt, wz + dwz * dt]

        # attitude
        dq = qmul(self.q, (0.0, self.w[0], self.w[1], self.w[2]))
        self.q = qnorm(tuple(self.q[i] + 0.5 * dq[i] * dt for i in range(4)))

        # translation (ENU)
        thrust_world = qrot(self.q, (0.0, 0.0, total))
        acc = [(thrust_world[i] - LIN_DRAG * self.vel[i]) / MASS for i in range(3)]
        acc[2] -= GRAVITY
        self.vel = [self.vel[i] + acc[i] * dt for i in range(3)]
        self.pos = [self.pos[i] + self.vel[i] * dt for i in range(3)]

        # ground contact: rest on the ground until thrust lifts the vehicle
        if self.pos[2] <= 0.0:
            self.pos[2] = 0.0
            if self.vel[2] < 0.0 or acc[2] < 0.0:
                self.on_ground = True
                self.vel = [0.0, 0.0, 0.0]
                self.w = [0.0, 0.0, 0.0]
                _, _, yaw = euler_ned_from_q_enu_flu(self.q)
                self.q = q_enu_flu_from_euler_ned(0.0, 0.0, yaw)
                acc = [0.0, 0.0, 0.0]
        else:
            self.on_ground = False

        # accelerometer: specific force = a - g, in body
        self.f_body = qrot_inv(self.q, (acc[0], acc[1], acc[2] + GRAVITY))

    def state_json(self):
        flu_to_frd = lambda v: (v[0], -v[1], -v[2])
        enu_to_ned = lambda v: (v[1], v[0], -v[2])
        return json.dumps({
            "timestamp": self.t,
            "imu": {"gyro": flu_to_frd(self.w), "accel_body": flu_to_frd(self.f_body)},
            "position": enu_to_ned(self.pos),
            "velocity": enu_to_ned(self.vel),
            "quaternion": q_ned_frd_from_q_enu_flu(self.q),
        })


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-I", "--instance", type=int, default=0)
    ap.add_argument("--port", type=int, help="UDP port (default 9002 + 10*instance)")
    ap.add_argument("--speed", type=float, default=1.0, help="real-time factor; 0 = as fast as possible")
    ap.add_argument("--hold", help="test stand: fixed attitude roll,pitch,yaw in degrees (NED/FRD Euler)")
    ap.add_argument("--log", help="CSV file for ground truth at 50 Hz")
    ap.add_argument("--thrust-max", type=float, default=THRUST_MAX, help="N per motor at full command")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many sim seconds (0 = run forever)")
    args = ap.parse_args()

    globals()["THRUST_MAX"] = args.thrust_max
    port = args.port or 9002 + 10 * args.instance
    hold = None
    if args.hold:
        hold = tuple(math.radians(float(v)) for v in args.hold.split(","))

    quad = Quad(hold)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    print("json_physics: listening on udp://127.0.0.1:%d%s" % (port, " (test stand)" if hold else ""),
          file=sys.stderr, flush=True)

    log = open(args.log, "w") if args.log else None
    if log:
        log.write("t,x_e,y_n,z_u,vz,roll_deg,pitch_deg,yaw_deg,pwm0,pwm1,pwm2,pwm3\n")

    last_frame = None
    last_reply = None
    wall0 = None
    next_log = 0.0
    try:
        while True:
            data, addr = sock.recvfrom(256)
            if len(data) < SERVO_SIZE:
                continue
            magic, rate, frame, *pwm = struct.unpack(SERVO_FMT, data[:SERVO_SIZE])
            if magic != SERVO_MAGIC:
                continue
            if last_frame is not None and frame == last_frame and last_reply:
                sock.sendto(last_reply, addr)        # resend: SITL missed our reply
                continue
            if last_frame is not None and frame < last_frame:
                print("json_physics: SITL restarted, resetting vehicle", file=sys.stderr, flush=True)
                quad.reset()
                wall0 = None
            last_frame = frame

            quad.step(pwm, 1.0 / (rate or 1000))
            last_reply = ("\n" + quad.state_json() + "\n").encode()

            if args.speed > 0:
                if wall0 is None:
                    wall0 = time.monotonic() - quad.t / args.speed
                delay = wall0 + quad.t / args.speed - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            sock.sendto(last_reply, addr)

            if log and quad.t >= next_log:
                next_log += 0.02
                r, p, y = (math.degrees(a) for a in euler_ned_from_q_enu_flu(quad.q))
                log.write("%.3f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%d,%d,%d,%d\n" % (
                    quad.t, quad.pos[0], quad.pos[1], quad.pos[2], quad.vel[2], r, p, y, *pwm[:4]))
            if args.duration and quad.t >= args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if log:
            log.close()


if __name__ == "__main__":
    main()
