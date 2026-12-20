"""
Mô phỏng 3 - PID xếp tầng angle -> rate trên mô hình một trục roll (pid.ino,
control_task.ino).

    roll_sp --[pid_tilt_roll]--> rate_sp --[pid_rate_roll]--> u_roll --> mixer
                     ^                              ^
                 roll (Kalman 1D)              gyro (sau DLPF)

Mô hình vật lý một trục (giống drone gắn trên giá thử roll):
    u_roll (đơn vị ESC) -> động cơ (quán tính bậc 1) -> mômen roll -> J*alpha

Bốn thí nghiệm:
  A. Đáp ứng bậc thang 10 độ với đúng hệ số của firmware.
  B. Thay đổi Kp tầng rate.
  C. Khâu I khử sai số tĩnh khi trọng tâm lệch (mômen nhiễu không đổi).
  D. Thay đổi Kd tầng rate.

Toàn bộ thông số mô hình là GIẢ THIẾT ước lượng cho khung 5 inch, chưa đo trên
drone thật (xem simulation/README.md). Kết quả dùng để hiểu xu hướng, không dùng
để chọn hệ số bay thật.

Chạy:  python sim_pid_cascade.py
"""

import math
import os
from dataclasses import dataclass, field

import matplotlib.pyplot as plt
import numpy as np

from fc_algorithms import DT_CTRL, GAINS, Kalman1D, PidState, pid_step

FIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
os.makedirs(FIG_DIR, exist_ok=True)


@dataclass
class Plant:
    """Thông số giả thiết của khung 5 inch, motor 2205 2300KV, pin 3S."""
    inertia: float = 0.0025       # J_xx (kg m^2)
    thrust_per_unit: float = 0.0086   # N trên mỗi đơn vị ESC (800 đơn vị ~ 0.7 kg lực)
    arm_roll: float = 0.078       # cánh tay đòn trục roll của khung X (m)
    tau_motor: float = 0.03       # hằng số thời gian động cơ + cánh (s)
    gyro_dlpf_hz: float = 5.0     # IMU_DLPF_GYRO = 0x06 -> 5 Hz (datasheet ICM-20602)
    damping: float = 0.002        # cản không khí trục roll (N m s/rad)
    substeps: int = 10            # tích phân vật lý nhỏ hơn chu kì điều khiển

    def torque_per_unit(self):
        # Mixer quad X: 4 motor, mỗi motor nhận +-u_roll -> mômen = 4 * u * kT * L
        return 4 * self.thrust_per_unit * self.arm_roll


@dataclass
class Gains:
    rate: dict = field(default_factory=lambda: dict(GAINS["rate_roll"]))
    tilt: dict = field(default_factory=lambda: dict(GAINS["tilt_roll"]))


def simulate(gains=None, plant=None, t_end=6.0, step_time=0.5, step_deg=10.0,
             disturbance_nm=0.0, dist_time=None, smooth_setpoint=True, seed=3,
             noise=True):
    gains = gains or Gains()
    plant = plant or Plant()
    rng = np.random.default_rng(seed)
    n = int(t_end / DT_CTRL)
    t = np.arange(n) * DT_CTRL

    theta = 0.0          # góc thật (rad)
    omega = 0.0          # tốc độ góc thật (rad/s)
    torque_motor = 0.0   # mômen do động cơ tạo ra (N m), có trễ bậc 1
    gyro_filt = 0.0      # gyro sau DLPF (dps)
    alpha_dlpf = DT_CTRL / (DT_CTRL + 1 / (2 * math.pi * plant.gyro_dlpf_hz))

    kf = Kalman1D()
    st_tilt, st_rate = PidState(), PidState()
    roll_sp = 0.0
    log = {k: np.zeros(n) for k in ("roll", "roll_est", "roll_sp", "rate",
                                    "rate_sp", "u", "i_term")}
    h = DT_CTRL / plant.substeps
    k_tq = plant.torque_per_unit()

    for k in range(n):
        # ---- Cảm biến ----
        rate_true_dps = math.degrees(omega)
        g_noise = rng.normal(0, 0.05) if noise else 0.0
        gyro_filt += alpha_dlpf * (rate_true_dps + g_noise - gyro_filt)
        acc_noise = rng.normal(0, 0.05) if noise else 0.0
        acc_roll = math.degrees(math.atan2(math.sin(theta) + acc_noise, math.cos(theta)))
        roll_est = kf.update(gyro_filt, acc_roll)

        # ---- Lệnh tay điều khiển, lọc mượt như rc_fetch_and_map() ----
        target = step_deg if t[k] >= step_time else 0.0
        if smooth_setpoint:
            roll_sp = roll_sp * 0.95 + target * 0.05
        else:
            roll_sp = target

        # ---- PID xếp tầng như mode_angle() ----
        rate_sp = pid_step(st_tilt, roll_sp - roll_est, **gains.tilt)
        u = pid_step(st_rate, rate_sp - gyro_filt, **gains.rate)

        # ---- Vật lý ----
        dist = disturbance_nm if (dist_time is None or t[k] >= dist_time) else 0.0
        for _ in range(plant.substeps):
            torque_motor += (k_tq * u - torque_motor) * h / plant.tau_motor
            alpha = (torque_motor + dist - plant.damping * omega) / plant.inertia
            omega += alpha * h
            theta += omega * h

        log["roll"][k] = math.degrees(theta)
        log["roll_est"][k] = roll_est
        log["roll_sp"][k] = roll_sp
        log["rate"][k] = rate_true_dps
        log["rate_sp"][k] = rate_sp
        log["u"][k] = u
        log["i_term"][k] = st_rate.integral
    return t, log


def step_metrics(t, y, sp_final, t0):
    """Độ vọt lố (%), thời gian lên 10-90% (s), thời gian xác lập 5% (s)."""
    m = t >= t0
    tt, yy = t[m] - t0, y[m]
    peak = float(np.max(yy))
    overshoot = max(0.0, (peak - sp_final) / sp_final * 100)
    try:
        t10 = tt[np.argmax(yy >= 0.1 * sp_final)]
        t90 = tt[np.argmax(yy >= 0.9 * sp_final)]
        rise = float(t90 - t10)
    except ValueError:
        rise = float("nan")
    outside = np.where(np.abs(yy - sp_final) > 0.05 * sp_final)[0]
    settle = float(tt[outside[-1]]) if len(outside) else 0.0
    return overshoot, rise, settle


def main():
    print("=== Mô phỏng 3: PID xếp tầng trục roll ===")
    print(f"Mômen trên mỗi đơn vị u_roll: {Plant().torque_per_unit() * 1000:.2f} mN m")

    # ---- A. Hệ số firmware ----
    t, lg = simulate()
    ov, rise, settle = step_metrics(t, lg["roll"], 10.0, 0.5)
    print(f"A. Hệ số firmware: vọt lố {ov:.1f} %, thời gian lên {rise * 1000:.0f} ms, "
          f"xác lập 5 % sau {settle:.2f} s")

    fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axs[0].plot(t, lg["roll_sp"], "k--", lw=1, label="Góc mong muốn (đã lọc mượt)")
    axs[0].plot(t, lg["roll"], color="tab:blue", lw=1.4, label="Góc thật")
    axs[0].plot(t, lg["roll_est"], color="tab:orange", lw=0.9, label="Góc ước lượng (Kalman)")
    axs[0].set_ylabel("Góc roll (độ)")
    axs[0].legend(fontsize=8)
    axs[0].set_title("Đáp ứng bậc thang 10 độ với hệ số PID của firmware")
    axs[1].plot(t, lg["rate_sp"], "k--", lw=1, label="Tốc độ góc mong muốn (tầng ngoài)")
    axs[1].plot(t, lg["rate"], color="tab:blue", lw=1.2, label="Tốc độ góc thật")
    axs[1].set_ylabel("Tốc độ góc (độ/s)")
    axs[1].legend(fontsize=8)
    axs[2].plot(t, lg["u"], color="tab:red", lw=1.0)
    axs[2].set_ylabel("u_roll (đơn vị ESC)")
    axs[2].set_xlabel("Thời gian (s)")
    for a in axs:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "pid_step_firmware.png"), dpi=150)

    # ---- B. Kp tầng rate ----
    fig, ax_ = plt.subplots(figsize=(10, 4))
    print("B. Thay đổi Kp tầng rate:")
    for kp, c in [(0.2, "tab:green"), (0.5, "tab:blue"), (1.2, "tab:red")]:
        g = Gains()
        g.rate["kp"] = kp
        t, lg = simulate(gains=g, noise=False)
        ov, rise, settle = step_metrics(t, lg["roll"], 10.0, 0.5)
        print(f"   Kp_rate = {kp:4.2f}: vọt lố {ov:5.1f} %, lên {rise * 1000:4.0f} ms, "
              f"xác lập {settle:.2f} s")
        ax_.plot(t, lg["roll"], color=c, lw=1.3, label=f"Kp_rate = {kp}")
    ax_.plot(t, lg["roll_sp"], "k--", lw=1, label="Góc mong muốn")
    ax_.set_xlabel("Thời gian (s)")
    ax_.set_ylabel("Góc roll (độ)")
    ax_.set_title("Ảnh hưởng của Kp tầng rate")
    ax_.legend(fontsize=8)
    ax_.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "pid_kp_sweep.png"), dpi=150)

    # ---- C. Khâu I với mômen nhiễu (trọng tâm lệch) ----
    dist = 0.03   # N m, ~ pin lệch tâm 1 cm với drone 0.6 kg... (giả thiết)
    fig, axs = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    print(f"C. Mômen nhiễu {dist * 1000:.0f} mN m xuất hiện tại t = 1 s, góc mong muốn 0:")
    for ki, c in [(0.0, "tab:red"), (1.4, "tab:blue"), (4.0, "tab:green")]:
        g = Gains()
        g.rate["ki"] = ki
        t, lg = simulate(gains=g, step_deg=0.0, disturbance_nm=dist, dist_time=1.0,
                         t_end=8.0, noise=False)
        err_end = float(np.mean(lg["roll"][t > 7.0]))
        print(f"   Ki_rate = {ki:3.1f}: góc lệch cuối {err_end:+6.2f} độ, "
              f"khâu I cuối {lg['i_term'][-1]:+6.1f}")
        axs[0].plot(t, lg["roll"], color=c, lw=1.3, label=f"Ki_rate = {ki}")
        axs[1].plot(t, lg["i_term"], color=c, lw=1.1)
    axs[0].axhline(0, color="k", ls="--", lw=0.8)
    axs[0].set_ylabel("Góc roll (độ)")
    axs[0].set_title("Khâu tích phân bù mômen nhiễu do lệch trọng tâm")
    axs[0].legend(fontsize=8)
    axs[1].set_ylabel("Khâu I tầng rate")
    axs[1].set_xlabel("Thời gian (s)")
    for a in axs:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "pid_integral_disturbance.png"), dpi=150)

    # ---- D. Kd tầng rate ----
    fig, ax_ = plt.subplots(figsize=(10, 4))
    print("D. Thay đổi Kd tầng rate:")
    for kd, c in [(0.0, "tab:red"), (0.03, "tab:blue"), (0.08, "tab:green")]:
        g = Gains()
        g.rate["kd"] = kd
        t, lg = simulate(gains=g, noise=False)
        ov, rise, settle = step_metrics(t, lg["roll"], 10.0, 0.5)
        print(f"   Kd_rate = {kd:4.2f}: vọt lố {ov:5.1f} %, lên {rise * 1000:4.0f} ms, "
              f"xác lập {settle:.2f} s")
        ax_.plot(t, lg["roll"], color=c, lw=1.3, label=f"Kd_rate = {kd}")
    ax_.plot(t, lg["roll_sp"], "k--", lw=1, label="Góc mong muốn")
    ax_.set_xlabel("Thời gian (s)")
    ax_.set_ylabel("Góc roll (độ)")
    ax_.set_title("Ảnh hưởng của Kd tầng rate")
    ax_.legend(fontsize=8)
    ax_.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "pid_kd_sweep.png"), dpi=150)
    print(f"\nĐã lưu hình vào {FIG_DIR}")


if __name__ == "__main__":
    main()
