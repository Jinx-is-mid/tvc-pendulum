import math
import random
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, RadioButtons, Slider

# meters, kg, newtons, degrees. weights are from the mass budget, not weighed yet
FAN_ARM = 0.25
TOP_ARM = 0.31
BALLAST_ARM = 0.37
FULL_THRUST = 5.9
THROTTLE = 0.80  # use 0.60 for the early tests
THRUST = FULL_THRUST * THROTTLE ** 2
FRICTION = 0.007  # total guess
GRAVITY = 9.81

MAX_GIMBAL = 10.0
SERVO_LAG = 0.04
SERVO_SPEED = 400.0
STOP_ANGLE = 45.0

ANGLE_NOISE = 0.2
RATE_NOISE = 0.5

# negative cg_drop = top heavy
CONFIGS = {
    "A: hangs (no ballast)": {"mass": 0.619, "inertia": 0.0233, "cg_drop": 0.030, "ballast": 0},
    "B: neutral (51 g)": {"mass": 0.670, "inertia": 0.0301, "cg_drop": 0.0, "ballast": 51},
    "C: falls over (79 g)": {"mass": 0.698, "inertia": 0.0340, "cg_drop": -0.015, "ballast": 79},
}

GOOD_KP, GOOD_KI, GOOD_KD = 2.0, 1.5, 0.5

PUSH = 80.0
DT = 0.005


class Rig:
    def __init__(self, config):
        self.set_config(config)
        self.kp = self.ki = self.kd = 0.0
        self.target = 0.0
        self.reset()

    def set_config(self, config):
        self.mass = config["mass"]
        self.inertia = config["inertia"]
        self.cg_drop = config["cg_drop"]
        self.ballast = config["ballast"]

    def reset(self):
        self.angle = 0.0
        self.rate = 0.0
        self.gimbal = 0.0
        self.integral = 0.0
        self.t = 0.0

    def controller(self):
        measured_angle = self.angle + random.gauss(0, ANGLE_NOISE)
        measured_rate = self.rate + random.gauss(0, RATE_NOISE)
        error = self.target - measured_angle

        p_and_d = self.kp * error - self.kd * measured_rate

        # stop adding up once the gimbal is maxed or it overshoots like crazy
        new_integral = self.integral + self.ki * error * DT
        if abs(p_and_d + new_integral) < MAX_GIMBAL or abs(new_integral) < abs(self.integral):
            self.integral = new_integral
        if self.ki == 0:
            self.integral = 0.0

        command = p_and_d + self.integral
        return max(-MAX_GIMBAL, min(MAX_GIMBAL, command))

    def step(self):
        command = self.controller()

        servo_rate = (command - self.gimbal) / SERVO_LAG
        servo_rate = max(-SERVO_SPEED, min(SERVO_SPEED, servo_rate))
        self.gimbal += servo_rate * DT

        fan = THRUST * FAN_ARM * math.sin(math.radians(self.gimbal))
        gravity = -self.mass * GRAVITY * self.cg_drop * math.sin(math.radians(self.angle))
        friction = -FRICTION * math.radians(self.rate)

        accel = math.degrees((fan + gravity + friction) / self.inertia)
        self.rate += accel * DT
        self.angle += self.rate * DT
        self.t += DT

        if abs(self.angle) > STOP_ANGLE:
            self.angle = math.copysign(STOP_ANGLE, self.angle)
            self.rate = 0.0


def main():
    first_config = list(CONFIGS)[0]
    rig = Rig(CONFIGS[first_config])

    window = 10.0
    size = int(window / DT)
    times = deque(maxlen=size)
    angles = deque(maxlen=size)
    targets = deque(maxlen=size)
    gimbals = deque(maxlen=size)

    fig = plt.figure("TVC pendulum simulator", figsize=(11, 7))
    ax_rig = fig.add_axes([0.03, 0.34, 0.36, 0.64])
    ax_angle = fig.add_axes([0.48, 0.64, 0.49, 0.30])
    ax_gimbal = fig.add_axes([0.48, 0.37, 0.49, 0.18])

    ax_rig.set_xlim(-0.42, 0.42)
    ax_rig.set_ylim(-0.46, 0.52)
    ax_rig.set_aspect("equal")
    ax_rig.axis("off")
    ax_rig.plot([0, 0], [-0.42, 0.42], ls=":", color="0.75", lw=1)
    target_line, = ax_rig.plot([], [], ls="--", color="tab:green", lw=1.5)
    rod_line, = ax_rig.plot([], [], color="0.6", lw=3)
    body_line, = ax_rig.plot([], [], color="0.35", lw=8, solid_capstyle="round")
    ballast_dot, = ax_rig.plot([], [], "s", color="0.15", ms=10)
    air_line, = ax_rig.plot([], [], color="tab:blue", lw=5, alpha=0.35)
    fan_line, = ax_rig.plot([], [], color="tab:orange", lw=16, solid_capstyle="butt")
    ax_rig.plot(0, 0, "o", color="black", ms=11, zorder=4)
    cg_dot, = ax_rig.plot([], [], "o", color="tab:red", ms=7, zorder=5)
    readout = ax_rig.text(-0.42, 0.51, "", va="top", fontsize=11, family="monospace")
    ax_rig.text(0, -0.46, "black dot = pivot   red = balance point (CG)\nsquare = ballast",
                fontsize=9, color="0.35", ha="center", va="bottom")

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

    s_kp = Slider(fig.add_axes([0.12, 0.23, 0.43, 0.03]), "Kp", 0, 4, valinit=0)
    s_ki = Slider(fig.add_axes([0.12, 0.17, 0.43, 0.03]), "Ki", 0, 5, valinit=0)
    s_kd = Slider(fig.add_axes([0.12, 0.11, 0.43, 0.03]), "Kd", 0, 1.5, valinit=0)
    s_target = Slider(fig.add_axes([0.12, 0.05, 0.43, 0.03]), "Target (deg)", -40, 40,
                      valinit=0, valstep=1)

    def sliders_changed(_):
        rig.kp, rig.ki, rig.kd = s_kp.val, s_ki.val, s_kd.val
        rig.target = s_target.val

    for slider in (s_kp, s_ki, s_kd, s_target):
        slider.on_changed(sliders_changed)

    ax_radio = fig.add_axes([0.62, 0.13, 0.23, 0.15])
    radio = RadioButtons(ax_radio, list(CONFIGS))
    b_push = Button(fig.add_axes([0.86, 0.22, 0.11, 0.06]), "Push")
    b_reset = Button(fig.add_axes([0.86, 0.14, 0.11, 0.06]), "Reset")
    b_good = Button(fig.add_axes([0.62, 0.04, 0.17, 0.06]), "Good gains")
    b_zero = Button(fig.add_axes([0.80, 0.04, 0.17, 0.06]), "Zero gains")

    def clear():
        rig.reset()
        for data in (times, angles, targets, gimbals):
            data.clear()

    def change_config(label):
        rig.set_config(CONFIGS[label])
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

    clock = {"last": time.perf_counter(), "owed": 0.0}

    def update(_):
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

        a = math.radians(rig.angle)
        dx, dy = math.sin(a), -math.cos(a)
        fan_x, fan_y = FAN_ARM * dx, FAN_ARM * dy
        body_line.set_data([-TOP_ARM * dx, fan_x], [-TOP_ARM * dy, fan_y])
        rod_line.set_data([-TOP_ARM * dx, -(BALLAST_ARM + 0.03) * dx],
                          [-TOP_ARM * dy, -(BALLAST_ARM + 0.03) * dy])
        ballast_dot.set_data([-BALLAST_ARM * dx], [-BALLAST_ARM * dy])
        ballast_dot.set_visible(rig.ballast > 0)
        cg_dot.set_data([rig.cg_drop * dx], [rig.cg_drop * dy])

        g = math.radians(rig.angle - rig.gimbal)
        gx, gy = math.sin(g), -math.cos(g)
        fan_line.set_data([fan_x, fan_x + 0.05 * gx], [fan_y, fan_y + 0.05 * gy])
        air_line.set_data([fan_x + 0.05 * gx, fan_x + 0.13 * gx],
                          [fan_y + 0.05 * gy, fan_y + 0.13 * gy])

        tgt = math.radians(rig.target)
        target_line.set_data([0, 0.38 * math.sin(tgt)], [0, -0.38 * math.cos(tgt)])
        readout.set_text(f"angle  {rig.angle:6.1f} deg\n"
                         f"target {rig.target:6.1f} deg\n"
                         f"gimbal {rig.gimbal:6.1f} deg")

        ago = [t - rig.t for t in times]
        angle_line.set_data(ago, angles)
        target_trace.set_data(ago, targets)
        gimbal_line.set_data(ago, gimbals)

    # has to be saved to a variable or it just stops
    animation = FuncAnimation(fig, update, interval=33, cache_frame_data=False)
    plt.show()
    return animation


if __name__ == "__main__":
    main()
