# Physics of the Magis simulation

How `MagisPlugin` (`src/MagisPlugin.cc`) turns the firmware's motor commands into
motion, and how it turns that motion back into the sensor data the firmware reads.
All formulas here are the ones in the code. Values are the `magis_x2` defaults.

See also [`../../../swarm/magis_bringup/docs/DESIGN.md`](../../../swarm/magis_bringup/docs/DESIGN.md) for
the data flow and software design around the plugin.

---

## 1. The model in one picture

```
            firmware motor commands  pwm_i  (µs, 1000..2000)
                         │
                         ▼
   u_i = (pwm_i − 1000) / 1000            normalised command, 0..1
   c_i ← c_i + (u_i − c_i)·min(dt/τ, 1)   motor spin-up lag (first order, τ = 30 ms)
   T_i = T_max · c_i²                     thrust per rotor (N), along body +z
   Q   = Σ d_i · k_Q · T_i                yaw reaction torque (N·m), about body +z
   F_d = −k_d · v                         linear drag (N), world frame
                         │
                         ▼
   Gazebo / ODE integrates one rigid body (m, I) with gravity, ground contact
   and the forces above, step dt = 1 ms
                         │
                         ▼
   gyro  = body angular velocity          (exact)
   accel = R^T (Δv/dt − g)                specific force, from velocity differencing
   pose, velocity, quaternion             (exact)  ──► JSON to the SITL ──► sensor registers
```

The vehicle is **one rigid body**. Rotors are not separate links: their effect is a set
of forces and one torque applied to `base_link` each step. The meshes (body, shell,
motors, props, guards) are visual only. The props spin on screen through a separate
visual plugin (`MagisPropVisual`) that reads each rotor's command `c_i`. That rotation is
drawn only and has no effect on the physics: no prop inertia or gyroscopic torque.

## 2. Coordinate frames

| Frame | Axes | Used by |
|---|---|---|
| Gazebo world | ENU: x east, y north, z up | Gazebo, `/droneK/odom` (`world`) |
| Gazebo body (`base_link`) | FLU: x forward, y left, z up | Gazebo, rotor positions, ROS `base_link` |
| ArduPilot JSON world | NED: x north, y east, z down | the JSON message to the SITL |
| ArduPilot JSON body | FRD: x forward, y right, z down | the JSON message to the SITL |
| MagisV2 board frame | FLU | the firmware (roll + = right side down, pitch + = nose down, heading clockwise from north) |

Conversions in the plugin:

- **Vectors, ENU → NED**: `(x, y, z) → (y, x, −z)`. Used for position and velocity.
- **Vectors, FLU → FRD**: `(x, y, z) → (x, −y, −z)`. Used for gyro and accelerometer.
  FRD → FLU is the same map, which is how the SITL converts back.
- **Attitude**: Gazebo's quaternion `q_ENU←FLU` rotates body vectors into the world.
  The JSON needs `q_NED←FRD`:

  ```
  q_NED←FRD = q_NED←ENU · q_ENU←FLU · q_FLU←FRD
  q_NED←ENU = (w, x, y, z) = (0, √½, √½, 0)   180° about (1, 1, 0)/√2: swaps x and y, negates z
  q_FLU←FRD = (0, 1, 0, 0)                     180° about x: negates y and z
  ```

## 3. One physics step

Gazebo runs at `max_step_size = 0.001` s (1 kHz). It calls two hooks per step on
every vehicle:

1. **`OnUpdateBegin`**, before the physics step:
   - Wait for this vehicle's motor packet from its SITL (lockstep; see DESIGN.md).
   - Compute and apply the rotor forces, yaw torque and drag (sections 4–6).
2. ODE integrates every body for `dt`: gravity, contacts, applied forces.
3. **`OnUpdateEnd`**, after the step:
   - Compute the specific force from the velocity change over this step (section 7).
   - If a motor packet arrived this step, send the state back as JSON.

Forces added with `AddLinkForce` / `AddForce` / `AddRelativeTorque` apply to one step
only, so they are recomputed every step.

## 4. Rotor model

### 4.1 Command → thrust

The firmware's mixer writes one value per motor, in microseconds. The motor is assumed
linear in "speed", with thrust proportional to speed squared:

```
u_i = clamp((pwm_i − 1000) / 1000, 0, 1)      (pwm_i < 1000 → 0)
T_i = T_max · c_i²
```

`T_max` (`thrust_max`) is the thrust of one rotor at full command.

**Choosing T_max: hover at mid-stick.** At hover, 4·T_hover = m·g:

```
m = 0.060 kg, g = 9.80665 m/s²   →   T_hover = 0.1471 N per rotor
T_max = 0.59 N                   →   c_hover = √(0.1471 / 0.59) = 0.499   →   pwm ≈ 1499 µs
```

This is deliberate. MagisV2's altitude hold starts from `initialThrottleHold = 1500` and
resets its velocity integrator whenever the throttle stick is centred, so a vehicle
that hovers far from 1500 µs sinks or climbs after each stick release. An earlier
model hovered at about 1600 µs and showed exactly that. Change `T_max` with the mass:
`T_max = m·g / (4 · 0.5²) = m·g`.

### 4.2 Motor lag

Real motors take time to spin up. Each rotor keeps a state `c_i`, a first-order lag
toward the command:

```
c_i ← c_i + (u_i − c_i) · min(dt / τ, 1)       τ = motor_time_constant = 0.03 s
```

With `dt = 1 ms`, `c_i` moves 3.3 % of the remaining gap per step: 63 % of a step
change in 30 ms, 95 % in about 90 ms. This is the explicit Euler form of
`τ·ċ = u − c`.

### 4.3 Where the thrust acts

Each rotor's thrust is a force `(0, 0, T_i)` **in the body frame**, at the rotor
position `r_i` (body FLU), applied with `Link::AddLinkForce(force, offset)`.

> `Link::AddForceAtRelativePosition` looks similar, but its force is in the **world**
> frame. With it, thrust stays vertical when the body tilts, so the drone gets
> attitude torques but can never accelerate sideways. That was a real bug here.

A force at an offset also produces a torque `τ = r_i × F_i`. With `r_i = (x_i, y_i, 0)`
and `F_i = (0, 0, T_i)`:

```
τ_x (roll)  = Σ  y_i · T_i
τ_y (pitch) = Σ −x_i · T_i
```

Gazebo computes this itself from the offset. Rotor positions (mixer order, ±46 mm =
130 mm wheelbase / √2 / 2):

| Channel | Motor | Position (x, y) m | Yaw direction d_i | Prop spins (seen from above) |
|---|---|---|---|---|
| 0 | REAR_R | (−0.046, −0.046) | +1 | clockwise |
| 1 | FRONT_R | (+0.046, −0.046) | −1 | counter-clockwise |
| 2 | REAR_L | (−0.046, +0.046) | −1 | counter-clockwise |
| 3 | FRONT_L | (+0.046, +0.046) | +1 | clockwise |

Check against the firmware mixer (`flight/mixer.cpp`, quad X, columns throttle, roll,
pitch, yaw):

```
REAR_R  { 1, −1,  1, −1 }      FRONT_R { 1, −1, −1,  1 }
REAR_L  { 1,  1,  1,  1 }      FRONT_L { 1,  1, −1, −1 }
```

- **Positive roll command**: the right motors (y < 0) slow down and the left ones speed up.
  `τ_x = Σ y_i T_i` goes positive. A positive rotation about +x lifts the left side
  (y rotates toward z): right side down = firmware roll +. ✓
- **Positive pitch command**: the front motors (x > 0) slow down and the rear ones speed up.
  `τ_y = −Σ x_i T_i` goes positive, which in FLU is nose down = firmware pitch +. ✓

### 4.4 Yaw torque

A spinning prop pushes the body the opposite way through drag on the blades. The model
uses a torque proportional to thrust:

```
Q = Σ d_i · k_Q · T_i              k_Q = torque_per_thrust = 0.01 m,  about body +z
```

`d_i = +1` means the reaction torque on the body is +z (counter-clockwise from above),
so the prop itself spins clockwise.

**Getting the sign right.** The mixer applies yaw as

```
motor_i += −yaw_motor_direction · axisPID[YAW] · mixer_i.yaw        (yaw_motor_direction = 1)
```

so the effective yaw column is **minus** the table above. A positive `axisPID[YAW]`
(counter-clockwise in the firmware's FLU frame) speeds up REAR_R and FRONT_L. Those two
must therefore produce +z torque, which gives `d = −(mixer yaw column) = (+1, −1, −1, +1)`.
That matches Cleanflight's quad X (motor 1, REAR_R, spins clockwise).

With the sign wrong, the yaw loop is positive feedback. A perfectly symmetric simulation
never excites it, and an earlier version hovered with yaw at exactly 0.0°. After
any disturbance the drone spins up and crashes.

Magnitude: a 10 % thrust difference between the two prop pairs at hover gives
`Q ≈ 4 · 0.01 · 0.1 · 0.147 / 2 ≈ 3·10⁻⁴ N·m`. With `I_zz = 9·10⁻⁵ kg·m²` that is
about 3 rad/s².

## 5. Drag

```
F_drag = −k_d · v_world          k_d = linear_drag = 0.05 N per m/s
```

This is one linear term on the world-frame velocity of the centre of mass, applied with
`AddForce` (world frame). It sets the forward speed for a given tilt. In steady flight
at tilt θ, the horizontal thrust balances the drag:

```
m·g·tan θ = k_d · v     →     v = m·g·tan θ / k_d
θ = 1.2°  →  v = 0.060 · 9.81 · 0.0209 / 0.05 = 0.25 m/s
```

The Gazebo flight test measured 0.24–0.25 m/s at 1.2° tilt. The time constant of speed
changes is `m / k_d = 1.2 s`.

There is no rotational drag. The firmware's rate loop damps rotation, as on the real
drone.

## 6. Rigid body

ODE integrates Newton–Euler for `base_link`:

```
m · a      = Σ F_i (thrust, rotated to world) + F_drag + m·g + F_contact
I · ω̇ + ω × I ω = Σ r_i × F_i + Q ẑ + τ_contact          (body frame)
```

| Parameter | Value | Note |
|---|---|---|
| mass `m` | 0.060 kg | Pluto 1.2 with battery |
| `I_xx`, `I_yy` | 4.5·10⁻⁵ kg·m² | estimate: 4 × 5 g at 65 mm radius plus the body |
| `I_zz` | 9.0·10⁻⁵ kg·m² | |
| collision | box 0.16 × 0.16 × 0.02 m | guard span; its bottom is the motor bottoms |
| friction | μ = 1.0 | |
| contact | kp = 1e5, kd = 10, max_vel 0.1, min_depth 1 mm | |

Gravity is `(0, 0, −9.80665)` from the world file.

## 7. Sensor synthesis

The JSON state carries what an IMU and a GPS/mocap would measure, all from the
simulated body.

### 7.1 Gyroscope

```
gyro_FLU = link.RelativeAngularVel()          body angular velocity, rad/s, exact
gyro_FRD = (x, −y, −z)
```

### 7.2 Accelerometer: specific force

An accelerometer measures **specific force**: acceleration minus gravity, in the body
frame. At rest on the ground it reads +1 g upward, and in free fall it reads 0.

```
a_world  = (v_world[k] − v_world[k−1]) / dt     velocity difference over this step
f_body   = R^T · (a_world − g)                  g = (0, 0, −9.80665)
f_FRD    = (x, −y, −z)
```

`R^T` (`RotateVectorReverse`) rotates world vectors into the body. At rest:
`a = 0`, so `f = R^T(0, 0, +9.81)`. Level, that is `(0, 0, +9.81)` in FLU and
`(0, 0, −9.81)` in FRD, which the SITL converts back to +1 g on the board z axis.

Differencing velocity is noisy during ground contact (contact impulses inside one 1 ms
step). The firmware's accelerometer low-pass filter handles that, as it does with
real vibration.

### 7.3 Position, velocity, attitude

```
position_NED = (y, x, −z)_ENU                (m)
velocity_NED = (vy, vx, −vz)_ENU             (m/s)
quaternion   = q_NED←FRD                     (section 2)
timestamp    = Gazebo sim time               (s)
```

## 8. What the firmware finally reads (SITL side)

The SITL (`MagisV2/src/main/sitl/sitl_json.cpp`, `drivers/sitl/sitl_sensors.cpp`)
converts the JSON into the **raw register values** the real sensor drivers would read.
Everything after that is the unmodified firmware.

| Sensor | From JSON | Raw value the firmware reads |
|---|---|---|
| ICM-20948 gyro | `gyro` FRD → FLU, rad/s → °/s | `raw = °/s × 16.4` (±2000 °/s range, as configured by `GYRO_CONFIG_1 = 0x1F`) |
| ICM-20948 accel | `accel_body` FRD → FLU, m/s² → g | `raw = g × 4096` (±8 g, `acc_1G = 4096`) |
| AK09916 magnetometer | Earth field (0.33, 0, 0.33) G in NED, rotated by the quaternion into the body | `raw = gauss × 666.667`, with the inverse of the board's `CW180_DEG_FLIP` alignment applied |
| ICP-10111 barometer | altitude `h = −position_NED.z` | `p = 101325 · (1 − 2.25577·10⁻⁵ h)^5.25588` Pa, `T = 25 − 0.0065 h` °C, new value every 7 ms |
| INA219 battery | (not from JSON) | constant 3.9 V, 0 A |

**Gyro scale, as on the hardware.** The real driver configures ±2000 °/s
(16.4 LSB per °/s) but scales by `1/131`, the ±250 °/s factor. So the real Pluto's PID
and attitude code see body rates **8× smaller** than true, and its gains are tuned
around that. The SITL reproduces it exactly: it emits 16.4 LSB per °/s and leaves the
driver's `1/131`. Emitting 131 LSB per °/s instead (an earlier version) gave the rate
loops 8× their real gain and clipped the gyro at 250 °/s.

The firmware clock advances by the JSON timestamp difference (1 ms per step), so the
firmware runs one `loop()` per physics step and sees exactly the simulated time.

## 9. Parameters (SDF `<plugin>` elements)

| Element | Default | Meaning |
|---|---|---|
| `link_name` | `base_link` | body the forces act on |
| `fdm_addr`, `fdm_port_in` | `127.0.0.1`, `9002 + 10·instance` | UDP socket for the SITL |
| `lock_step` | 1 | wait for the SITL every step |
| `timeout_ms` | 1000 | max wait; after that, motors off until the SITL returns |
| `thrust_max` | 0.59 N | per-rotor thrust at full command |
| `torque_per_thrust` | 0.01 m | yaw torque / thrust, `k_Q` |
| `motor_time_constant` | 0.03 s | `τ` |
| `linear_drag` | 0.05 N·s/m | `k_d` |
| `<control channel="i">` | | `<position>` x y z (body FLU, m), `<direction>` ±1 (yaw reaction sign) |

The values to edit live in **`models/magis_x2/hardware.yaml`** (the hardware profile):
airframe (mass, inertia, thrust, drag, motor lag) and the drift model (§12).
`scripts/render_model.py` writes them into each drone's SDF (`--hardware my_pluto.yaml` for
another profile).

## 10. Fitting the model to a real drone

| Quantity | How to measure | Then set |
|---|---|---|
| mass | kitchen scale, with battery | `mass` (yaml); `thrust_max ≈ m·g` to keep hover at 1500 µs |
| hover throttle | real flight log (`rc/in` throttle in alt hold) | if it isn't ~1500, the real drone sags: set `thrust_max = m·g / (4·c²)` with `c = (pwm_hover − 1000)/1000` |
| speed vs tilt | fly at a fixed tilt, read speed from mocap | `linear_drag = m·g·tan θ / v` |
| inertia | bifilar pendulum, or from CAD | `ixx`, `iyy`, `izz` |
| motor lag | step the throttle on a test stand | `motor_time_constant` |
| yaw authority | yaw-rate step response | `torque_per_thrust` |

## 11. What the model leaves out

- **Aerodynamics**: no ground effect, blade flapping, induced drag, rotor wash between
  drones, or propeller inflow effects at speed. Drag is one linear term.
- **Motors and battery**: no voltage sag. Thrust doesn't drop as the battery drains, and
  the battery reads a constant 3.9 V.
- **Sensors**: the drift model (§12) adds accelerometer and gyro bias and noise. There's no
  temperature drift or vibration, and the magnetometer has no interference from motor currents.
- **Wind**: the drift model's steady wind and gusts only (no turbulence from other drones).
- **Rotor geometry**: motors in one plane (z = 0) at the centre-of-mass height.

These are the usual next steps to add, in the plugin (forces) or the SITL (sensor
noise), when the simulation needs to be harder than reality rather than ideal.

## 12. Drift model (why a hands-off drone wanders)

A real Pluto in altitude hold has no position hold: it drifts. The drift model reproduces the
causes, so a position controller (yours, closing the loop on mocap) has something real to
correct. It's on by default; `render_model.py --no-drift` gives the ideal drone.

| Error | Where it acts | Effect |
|---|---|---|
| accelerometer bias `b_a` (body, m/s²) | added to the JSON `accel_body` | the firmware's level reference is off by about `b_a / g` rad, so the drone hovers tilted and slides steadily. This is the main drift; 0.05 m/s² ≈ 0.3° ≈ 0.03 m/s |
| accelerometer noise σ_a | white noise per 1 kHz sample | filtered by the firmware; small attitude jitter |
| gyro bias `b_g`, noise σ_g | added to the JSON `gyro` | the firmware's gyro calibration at boot removes most of the bias; heading creep |
| thrust mismatch `s_i` | `T_i = s_i · T_max · c_i²` | the attitude loop's integrator compensates; transient tilt after throttle changes |
| wind: mean `w̄` + gusts `g` | drag on the velocity relative to the air: `F = −k_d (v − w̄ − g)` | with no position hold the drone is carried at about the wind speed |

Gusts are an Ornstein–Uhlenbeck process per horizontal axis:

```
g ← g − g · dt / τ + σ_g · √(2 dt / τ) · N(0, 1)       (stationary std σ_g, correlation time τ)
```

Each value is either **measured** (set it in `hardware.yaml`) or **random** within its range.
Random values are drawn once per drone by `render_model.py`, from a generator seeded by the
drone's UDP port, so they differ between drones and repeat between runs. Every drone's SDF
gets explicit values. `render_model.py` prints them (`droneK drift: accel bias [...]`, or all
of them with `--json`); copy them into a profile to keep them. The plugin's own
random draw (from `*_max`) is only used when an SDF has no explicit value, e.g. a model
rendered by hand.

| `hardware.yaml` | Plugin element | Default |
|---|---|---|
| `drift.imu.accel_bias` / `accel_bias_max` | `<accel_bias>x y z</accel_bias>` / `<accel_bias_max>` | random, ±0.05 m/s² (z: ±30 %) |
| `drift.imu.gyro_bias` / `gyro_bias_max` | `<gyro_bias>` / `<gyro_bias_max>` | random, ±0.005 rad/s |
| `drift.imu.accel_noise`, `gyro_noise` | `<accel_noise>`, `<gyro_noise>` | 0.3 m/s², 0.01 rad/s |
| `drift.motors.thrust_scale` / `thrust_mismatch` | `<thrust_scale>` in each `<control>` / `<thrust_mismatch>` | random, ±3 % |
| `drift.wind.mean` / `mean_max` | `<wind_mean>x y 0</wind_mean>` / `<wind_mean_max>` | random direction, up to 0.05 m/s |
| `drift.wind.gust`, `gust_tau` | `<wind_gust>`, `<wind_gust_tau>` | 0.05 m/s, 4 s |
| `drift.seed` | `<drift_seed>` | the UDP port |

Measuring your drone:
- **Accelerometer bias:** log `MSP_RAW_IMU` on a level surface. The firmware reports acc
  in 1/512 g units, and the bias is `reading × 9.81 / 512` m/s² per axis after removing
  1 g on z.
- **Thrust scale:** test-stand each motor at one command.
- **Wind:** your room's airflow, or 0.
