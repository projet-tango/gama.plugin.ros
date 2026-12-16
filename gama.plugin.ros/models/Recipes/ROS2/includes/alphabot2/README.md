# AlphaBot2 with GAMA

Supports `10 Skill - AlphaBot2.gaml` and the `alphabot2` profile of the `ros_moving` skill.

## What the robot has, and what it lacks

The [Waveshare AlphaBot2](https://www.waveshare.com/wiki/AlphaBot2) is a differential-drive base: two
N20 gear motors (1:30, 6 V / 600 RPM) on 42 mm wheels, driven by a TB6612FNG, plus a caster. It has IR
obstacle sensors, a line-tracking array and a camera, but **no wheel encoder and no IMU**, and Waveshare
ships Python demos, not a ROS driver.

So two things are needed that other robots provide on their own:

| Missing | Provided by |
|---|---|
| a node that obeys `cmd_vel` | `alphabot2_bridge.py`, in this folder, run on the Pi |
| a pose | the skill **estimates** it from the commands it sent (dead reckoning), unless a tracker publishes one |

An estimated pose drifts: every slip, uneven floor or tired battery adds up, and nothing corrects it.
`ros_estimated` is `true` in that case, and the model must say where the robot was put down by writing
`location` and `heading`. With a tracker — a camera looking down with ArUco tags, a motion-capture system
— set `pose_topic` and `pose_type` in the profile and the pose is measured instead.

## On the Pi

The bridge needs ROS 2 and the GPIO. With Ubuntu 24.04 and ROS 2 Jazzy on a 64-bit Pi (3B, 4, Zero 2 W):

```bash
sudo apt install ros-jazzy-ros-base python3-pip
pip install rpi-lgpio          # RPi.GPIO for recent kernels and the Pi 5; plain RPi.GPIO works on older systems
source /opt/ros/jazzy/setup.bash
python3 alphabot2_bridge.py --ros-args -r __ns:=/alphabot2
```

The original Pi Zero / Zero W is ARMv6 and cannot run ROS 2 binaries.

Same `ROS_DOMAIN_ID` on the Pi and on the machine running GAMA, same network, and multicast allowed
between them (DDS discovery uses it).

## Calibrating

### Why

The robot has no encoder: nothing measures how fast the wheels actually turn. The bridge turns a command
into motor power with a formula, and GAMA trusts that the robot did exactly what was asked to estimate
where it is. Calibrating makes the formula true for **your** robot, so that "0.2 m/s" really is 0.2 m/s.

For a command of `v` m/s forward and `w` rad/s counter-clockwise, the bridge computes:

```
left  wheel = (v − w × wheel_separation / 2) × (1 + trim)        (m/s)
right wheel = (v + w × wheel_separation / 2) × (1 − trim)

power (%)   = 0                                                            if the speed is 0
            = min_duty + (100 − min_duty) × |speed| / max_wheel_speed      otherwise, up to 100
```

| Parameter | What it is | Wrong, it makes the robot... |
|---|---|---|
| `invert_left`, `invert_right` | which way is forward for each motor | go backwards, or spin instead of driving |
| `min_duty` | the power below which the motors hum but do not turn | stall on slow commands (too low), jump forward on them (too high) |
| `trim` | how much weaker one motor is than the other | curve instead of driving straight |
| `max_wheel_speed` | how fast a wheel goes at full power | drive too far or not far enough |
| `wheel_separation` | the distance between the wheels, as the robot behaves | turn too much or not enough |

Each step depends on the ones before it: do them in order, and if you change one, redo the ones after it.

### Where the values are saved

In a parameter file, **one per robot**, kept on that robot. Start from `alphabot2_params.yaml`, next to
this README:

```bash
mkdir -p ~/alphabot2 && cp alphabot2_params.yaml ~/alphabot2/alphabot2_a.yaml
```

The file holds the values the bridge uses **and** a log of what you measured, with the date: if the robot
drives differently one day, the log tells whether it changed. With Docker, mount that folder rather than
copying the file into the image, or a rebuild loses the calibration:

```bash
docker run ... -v ~/alphabot2:/app/calibration ... \
    python3 alphabot2_bridge.py --ros-args -r __ns:=/alphabot2 --params-file /app/calibration/alphabot2_a.yaml
```

Several robots: give each one its own namespace (`__ns:=/alphabot2_a`, then `ros_name::"alphabot2_a"` in
GAMA; ROS names allow `_`, not `-`), otherwise they all obey the same commands.

### Before you start

- Charged batteries: a tired battery gives less power, and every value changes with it.
- The floor the robot will drive on: carpet needs more power than tiles.
- A tape measure, masking tape for marks on the floor, about 1.5 m of free space.
- **Stop the bridge**: the bridge and `alphabot2_duty_test.py` cannot hold the motor pins at the same time
  ("GPIO not allocated" or "GPIO busy" when you forget).

The front of the robot is the side with the camera and the obstacle sensors.

### Step 1 - wheel directions

Without ROS, drive at 40 % for 2 s, forward then spinning:

```bash
python3 alphabot2_duty_test.py straight --start 40 --max 40
python3 alphabot2_duty_test.py spin --start 40 --max 40
```

`straight` must move the robot forwards, `spin` must turn it to its **left** (counter-clockwise, seen from
above). A gentle curve while going forwards is normal, no two motors are the same: step 3 corrects it.
Turning on the spot, or going backwards, is not:

| You see | Inverted wheel |
|---|---|
| `straight` goes backwards | both: `invert_left: true` and `invert_right: true` |
| `straight` spins to the left | left: `invert_left: true` |
| `straight` spins to the right | right: `invert_right: true` |
| `straight` is right, `spin` turns right | none: the two motors are swapped, swap their connectors |

Set the same values in `INVERT_LEFT` / `INVERT_RIGHT` at the top of `alphabot2_duty_test.py` and in your
parameter file, and check again.

### Step 2 - `min_duty`

Turning in place needs the most power, so measure with `spin`, raising the power by 1 % every 2 s:

```bash
python3 alphabot2_duty_test.py spin --start 4 --step 1
```

Note the first value at which the robot turns **steadily**, not just twitches, and press Ctrl+C. Add 2:
that is `min_duty`. Write it in the parameter file, and the value you saw in its log.

### Step 3 - driving straight: `trim` and `max_wheel_speed`

From now on, through the bridge. Start it with your file:

```bash
python3 alphabot2_bridge.py --ros-args -r __ns:=/alphabot2 --params-file /app/calibration/alphabot2_a.yaml
```

Stick 1.2 m of masking tape on the floor, put the robot at one end facing along it, and ask for 0.2 m/s
during 5 s. From anywhere with the `ros2` command and the same `ROS_DOMAIN_ID`:
a shell in the bridge's container, or your PC:

```bash
ros2 topic pub -t 50 -r 10 /alphabot2/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

A calibrated robot covers **1.09 m**, not 1 m: the last message leaves it running until the bridge's
watchdog stops it, about 0.45 s later. Measure with a tape measure, not by eye: a guess is easily 30 % off.
Measure two things, in metres:

- `d`, how far it went **along** the tape;
- `y`, how far it ended **beside** the tape: positive if to the left, negative if to the right.

Then compute the new values from the current ones:

```
trim            = trim + wheel_separation × y / (d² + y²)
max_wheel_speed = max_wheel_speed × d / 1.09
```

With a large curve the robot drove a little more than `d`, along an arc: the speed comes out slightly
low, and right once the curve is gone. Fix the curve first if it is far off.

For instance 0.9 m along and 0.12 m to the left, with `trim: 0.0`, `wheel_separation: 0.09` and
`max_wheel_speed: 1.0`, gives `trim: 0.013` and `max_wheel_speed: 0.83`. The trim is small but it matters:
1.5 % more power on one wheel moves the robot 12 cm over a metre. Save both, restart the bridge, and repeat
until it ends within a few centimetres of 1.09 m along the tape: two or three times. Write each run in the
log of the file.

Then check at half the speed, 0.1 m/s during 10 s, which should cover 1.05 m:

```bash
ros2 topic pub -t 100 -r 10 /alphabot2/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

If it curves again, and to the other side, the two motors do not need the same power to start: `trim`
alone cannot fix that. Calibrate at the speed the model uses (0.15 m/s for model 10) until that is fixed.

`max_wheel_speed` may come out higher than the robot could ever go at full power: the motors are not quite
linear, and the value is what makes the speeds you will actually use come out right. The half-speed check
tells whether one value is enough.

If the curve changes direction or size from one run to the next, the cause is not the motors: check that
the wheels are tight on their shafts and the caster turns freely, and that the floor is flat.

### Step 4 - `wheel_separation`

Put a strip of masking tape on the floor along the robot, to mark where it faces. Ask for half a turn, π/2
rad/s during 2 s, which the watchdog stretches to about 2.45 s, so **220°** on a calibrated robot:

```bash
ros2 topic pub -t 20 -r 10 /alphabot2/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 1.5708}}"
```

Measure the angle `a` it turned, in degrees. The new value is the current one times `220 / a`: 260° with
`wheel_separation: 0.09` gives `0.076`. A single spin varies, so do it three times and average `a` before
computing. Save it, restart the bridge, and check that it now turns about 220°. Start from the distance
between the wheels measured with a ruler; the value found here is usually a little different, because the
wheels slip when the robot turns on the spot.

### Step 5 - check, then GAMA

Model 10 drives the 1 m square. On a calibrated robot it should come back near its starting corner, a few
centimetres off after a lap: that drift is what an estimated pose cannot avoid. A robot that is far off,
or worse at each lap, needs steps 3 and 4 again.

The GAMA side is set in model 10's profile (see below). Keep its speeds within what the wheels can do:
`max_speed + max_turn_rate × π/180 × wheel_separation / 2` must stay below `max_wheel_speed`, otherwise the
outer wheel saturates at 100 % and the robot turns less than GAMA thinks.

Redo steps 2 to 4 when you change the floor, the batteries or the robot, or when the square drifts more
than it used to.

## In GAMA

The built-in `alphabot2` profile sends `{ns}/cmd_vel`, reliable, and names no pose and no odometry
topic. Tune it per kind of robot rather than per agent, by deriving a profile, as model 10 does:

```gaml
string profile <- ros_define_profile("my_alphabot2", "alphabot2", ["max_speed"::0.2, "max_turn_rate"::90.0]);
```

`ros_profile("alphabot2")` returns every setting there is.
