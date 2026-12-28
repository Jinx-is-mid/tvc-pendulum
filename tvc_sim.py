"""
TVC pendulum simulator
Run it with:  py tvc_sim.py

Drag the sliders to change the PID gains and watch what the rig does.
Every gain starts at 0, which means the controller is doing nothing.
"""

import math
import random
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, RadioButtons, Slider

# ---------------------------------------------------------------
# RIG NUMBERS
# These are guesses for now. Swap in real ones once we measure them.
# ---------------------------------------------------------------
MASS = 0.60            # kg, everything that swings (from the mass budget)
INERTIA = 0.028        # kg*m^2, how hard the body is to spin around the pivot
FAN_ARM = 0.30         # m, distance from the pivot down to the fan
THRUST = 4.0           # N, fan thrust (from the thrust test)
FRICTION = 0.007       # N*m per rad/s, bearing drag
GRAVITY = 9.81         # m/s^2

MAX_GIMBAL = 12.0      # deg, the farthest the gimbal can tilt the fan
SERVO_LAG = 0.04       # s, how long the servo takes to catch up
SERVO_SPEED = 400.0    # deg/s, top speed of the gimbal
STOP_ANGLE = 45.0      # deg, where the body hits the swing stops

ANGLE_NOISE = 0.2      # deg, wobble in the IMU angle reading
RATE_NOISE = 0.5       # deg/s, wobble in the IMU rate reading

# How far the balance point (CG) sits below the pivot, in meters.
# Negative means it sits above the pivot, so gravity tips the rig over.
CONFIGS = {
    "A: hangs (easy)": 0.08,
    "B: neutral": 0.0,
    "C: falls over (hard)": -0.03,
}

# Gains that work, for the "Good gains" button
GOOD_KP, GOOD_KI, GOOD_KD = 1.0, 1.5, 0.35

PUSH = 80.0            # deg/s of spin added by the Push button
DT = 0.005             # s, one step (200 per second, like the Nano will run)


class Rig:
    """The fake pendulum plus the PID controller that steers it."""

    def __init__(self, cg_drop):
        self.cg_drop = cg_drop
        self.kp = self.ki = self.kd = 0.0
        self.target = 0.0
        self.reset()

    def reset(self):
        self.angle = 0.0       # deg, 0 is straight up and down
        self.rate = 0.0        # deg/s
        self.gimbal = 0.0      # deg, where the fan is really pointing
        self.integral = 0.0    # deg, the I part's running total
        self.t = 0.0           # s

    def controller(self):
        """PID: turn the angle error into a gimbal command. This part goes on the Nano later."""
        measured_angle = self.angle + random.gauss(0, ANGLE_NOISE)
        measured_rate = self.rate + random.gauss(0, RATE_NOISE)
        error = self.target - measured_angle

        # P pushes harder the farther off we are.
        # D pushes against motion, which kills the swing.
        p_and_d = self.kp * error - self.kd * measured_rate

        # I slowly builds up to erase whatever error is left over.
        # It stops building when the gimbal is maxed out, so it can't run away.
        new_integral = self.integral + self.ki * error * DT
        if abs(p_and_d + new_integral) < MAX_GIMBAL or abs(new_integral) < abs(self.integral):
            self.integral = new_integral
        if self.ki == 0:
            self.integral = 0.0

        command = p_and_d + self.integral
        return max(-MAX_GIMBAL, min(MAX_GIMBAL, command))

    def step(self):
        """Move the simulation forward by one DT."""
        command = self.controller()

        # The servo chases the command but can't get there instantly.
        servo_rate = (command - self.gimbal) / SERVO_LAG
        servo_rate = max(-SERVO_SPEED, min(SERVO_SPEED, servo_rate))
        self.gimbal += servo_rate * DT

        # Add up everything trying to rotate the body (torque, in N*m).
        fan = THRUST * FAN_ARM * math.sin(math.radians(self.gimbal))
        gravity = -MASS * GRAVITY * self.cg_drop * math.sin(math.radians(self.angle))
        friction = -FRICTION * math.radians(self.rate)

        # Torque divided by inertia is angular acceleration.
        accel = math.degrees((fan + gravity + friction) / INERTIA)
        self.rate += accel * DT
        self.angle += self.rate * DT
        self.t += DT

        # Hitting a swing stop just stops the body.
        if abs(self.angle) > STOP_ANGLE:
            self.angle = math.copysign(STOP_ANGLE, self.angle)
            self.rate = 0.0


def main():
    first_config = list(CONFIGS)[0]
    rig = Rig(CONFIGS[first_config])

    # The last 10 seconds of data, for the graphs
    window = 10.0
    size = int(window / DT)
    times = deque(maxlen=size)
    angles = deque(maxlen=size)
    targets = deque(maxlen=size)
    gimbals = deque(maxlen=size)

    # ----- Window layout -----
    fig = plt.figure("TVC pendulum simulator", figsize=(11, 7))
    ax_rig = fig.add_axes([0.03, 0.36, 0.36, 0.58])
    ax_angle = fig.add_axes([0.48, 0.64, 0.49, 0.30])
    ax_gimbal = fig.add_axes([0.48, 0.37, 0.49, 0.18])

    # ----- Drawing of the rig -----
    ax_rig.set_xlim(-0.40, 0.40)
    ax_rig.set_ylim(-0.50, 0.28)
    ax_rig.set_aspect("equal")
    ax_rig.axis("off")
    ax_rig.plot([0, 0], [-0.48, 0.24], ls=":", color="0.75", lw=1)
    target_line, = ax_rig.plot([], [], ls="--", color="tab:green", lw=1.5)
    body_line, = ax_rig.plot([], [], color="0.35", lw=8, solid_capstyle="round")
    air_line, = ax_rig.plot([], [], color="tab:blue", lw=5, alpha=0.35)
    fan_line, = ax_rig.plot([], [], color="tab:orange", lw=16, solid_capstyle="butt")
    cg_dot, = ax_rig.plot([], [], "o", color="tab:red", ms=9, zorder=5)
    ax_rig.plot(0, 0, "o", color="black", ms=11, zorder=4)
    readout = ax_rig.text(-0.45, 0.31, "", va="top", fontsize=11, family="monospace")
    ax_rig.text(-0.35, -0.49, "black = pivot   red = balance point (CG)", fontsize=9, color="0.35")

    # ----- Graphs -----
    angle_line, = ax_angle.plot([], [], color="tab:blue", label="angle")
    target_trace, = ax_angle.plot([], [], ls="--", color="tab:green", label="target")
    ax_angle.set_xlim(-window, 0)
    ax_angle.set_ylim(-50, 50)
    ax_angle.set_ylabel("body angle (deg)")
    ax_angle.legend(loc="upper left", ncol=2, fontsize=9)
    ax_angle.grid(alpha=0.3)

    gimbal_line, = ax_gimbal.plot([], [], color="tab:orange")
    ax_gimbal.axhline(MAX_GIMBAL, color="tab:red", ls=":", lw=1)
    ax_gimbal.axhline(-MAX_GIMBAL, color="tab:red", ls=":", lw=1)
    ax_gimbal.set_xlim(-window, 0)
    ax_gimbal.set_ylim(-MAX_GIMBAL * 1.3, MAX_GIMBAL * 1.3)
    ax_gimbal.set_ylabel("gimbal (deg)")
    ax_gimbal.set_xlabel("seconds ago (red dots = gimbal maxed out)")
    ax_gimbal.grid(alpha=0.3)

    # ----- Sliders -----
    s_kp = Slider(fig.add_axes([0.12, 0.23, 0.45, 0.03]), "Kp", 0, 4, valinit=0)
    s_ki = Slider(fig.add_axes([0.12, 0.17, 0.45, 0.03]), "Ki", 0, 5, valinit=0)
    s_kd = Slider(fig.add_axes([0.12, 0.11, 0.45, 0.03]), "Kd", 0, 1.5, valinit=0)
    s_target = Slider(fig.add_axes([0.12, 0.05, 0.45, 0.03]), "Target (deg)", -40, 40,
                      valinit=0, valstep=1)

    def sliders_changed(_):
        rig.kp, rig.ki, rig.kd = s_kp.val, s_ki.val, s_kd.val
        rig.target = s_target.val

    for slider in (s_kp, s_ki, s_kd, s_target):
        slider.on_changed(sliders_changed)

    # ----- Buttons -----
    ax_radio = fig.add_axes([0.64, 0.13, 0.20, 0.15])
    radio = RadioButtons(ax_radio, list(CONFIGS))
    b_push = Button(fig.add_axes([0.86, 0.22, 0.11, 0.06]), "Push")
    b_reset = Button(fig.add_axes([0.86, 0.14, 0.11, 0.06]), "Reset")
    b_good = Button(fig.add_axes([0.64, 0.04, 0.16, 0.06]), "Good gains")
    b_zero = Button(fig.add_axes([0.81, 0.04, 0.16, 0.06]), "Zero gains")

    def clear():
        rig.reset()
        for data in (times, angles, targets, gimbals):
            data.clear()

    def change_config(label):
        rig.cg_drop = CONFIGS[label]
        clear()

    def push(_):
        rig.rate += PUSH

    def set_gains(kp, ki, kd):
        s_kp.set_val(kp)
        s_ki.set_val(ki)
        s_kd.set_val(kd)

    radio.on_clicked(change_config)
    b_push.on_clicked(push)
    b_reset.on_clicked(lambda _: clear())
    b_good.on_clicked(lambda _: set_gains(GOOD_KP, GOOD_KI, GOOD_KD))
    b_zero.on_clicked(lambda _: set_gains(0, 0, 0))

    # ----- Animation -----
    clock = {"last": time.perf_counter(), "owed": 0.0}

    def update(_):
        # Run however many steps are needed to keep up with real time.
        now = time.perf_counter()
        clock["owed"] += min(now - clock["last"], 0.2)
        clock["last"] = now
        while clock["owed"] >= DT:
            clock["owed"] -= DT
            rig.step()
            times.append(rig.t)
            angles.append(rig.angle)
            targets.append(rig.target)
            gimbals.append(rig.gimbal)

        # Draw the body. (dx, dy) points from the pivot down toward the fan.
        a = math.radians(rig.angle)
        dx, dy = math.sin(a), -math.cos(a)
        fan_x, fan_y = FAN_ARM * dx, FAN_ARM * dy
        body_line.set_data([-0.20 * dx, fan_x], [-0.20 * dy, fan_y])
        cg_dot.set_data([rig.cg_drop * dx], [rig.cg_drop * dy])

        # Draw the fan and its air, tilted by the gimbal.
        # Air goes one way, so the body gets pushed the other way.
        g = math.radians(rig.angle - rig.gimbal)
        gx, gy = math.sin(g), -math.cos(g)
        fan_line.set_data([fan_x, fan_x + 0.05 * gx], [fan_y, fan_y + 0.05 * gy])
        air_line.set_data([fan_x + 0.05 * gx, fan_x + 0.15 * gx],
                          [fan_y + 0.05 * gy, fan_y + 0.15 * gy])

        tgt = math.radians(rig.target)
        target_line.set_data([0, 0.42 * math.sin(tgt)], [0, -0.42 * math.cos(tgt)])
        readout.set_text(f"angle  {rig.angle:6.1f} deg\n"
                         f"target {rig.target:6.1f} deg\n"
                         f"gimbal {rig.gimbal:6.1f} deg")

        ago = [t - rig.t for t in times]
        angle_line.set_data(ago, angles)
        target_trace.set_data(ago, targets)
        gimbal_line.set_data(ago, gimbals)

    # Keep this in a variable or Python deletes the animation.
    animation = FuncAnimation(fig, update, interval=33, cache_frame_data=False)
    plt.show()
    return animation


if __name__ == "__main__":
    main()
