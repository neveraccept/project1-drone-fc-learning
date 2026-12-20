"""
Mô phỏng 1 - Ước lượng góc roll bằng Kalman 1D (imu_kalman_1d).

So sánh ba cách ước lượng góc từ dữ liệu IMU giả lập:
  (1) chỉ dùng gia tốc kế   - không trôi nhưng nhiễu, sai khi có gia tốc tuyến tính
  (2) chỉ tích phân gyro    - mượt nhưng trôi theo thời gian do bias
  (3) Kalman 1D của firmware - kết hợp hai nguồn trên

Thêm hai thí nghiệm:
  - thay đổi sigma_meas (độ tin vào gia tốc kế) để thấy sự đánh đổi trễ / nhiễu
  - tính độ lợi Kalman xác lập và hằng số thời gian complementary filter tương đương

Chạy:  python sim_kalman_angle.py      (ảnh lưu vào figures/)
"""

import math
import os

import matplotlib.pyplot as plt
import numpy as np

from fc_algorithms import DT_CTRL, Kalman1D, acc_angles_deg, kalman1d_steady_state

FIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
os.makedirs(FIG_DIR, exist_ok=True)

# ---------------------------------------------------------------------------
# Giả thiết mô phỏng (xem simulation/README.md, mục "Giả thiết")
# ---------------------------------------------------------------------------
T_END = 46.0                 # s
GYRO_NOISE_DPS = 0.05        # nhiễu trắng gyro sau DLPF (datasheet: 0.04 dps-rms @100 Hz)
GYRO_BIAS_RESIDUAL = 0.3     # bias còn sót sau hiệu chỉnh lúc khởi động (dps)
GYRO_BIAS_DRIFT = 0.002     # bias trôi thêm theo thời gian do nóng lên (dps mỗi giây)
ACC_NOISE_G = 0.10          # nhiễu gia tốc kế gồm cả rung động cơ còn lại sau DLPF (g)
IMU_OFFSET_M = 0.03          # IMU lệch 3 cm so với trục quay -> có gia tốc tiếp tuyến khi đổi góc
LATERAL_G = 0.15            # gia tốc ngang kéo dài (g) trong khoảng 41-44 s
LATERAL_START, LATERAL_END = 41.0, 44.0
SEED = 1


def true_roll_profile(t):
    """Quỹ đạo góc thật: đứng yên, các bước nghiêng 10/-15 độ, rồi dao động."""
    if t < 5:
        target = 0.0
    elif t < 12:
        target = 10.0
    elif t < 19:
        target = -15.0
    elif t < 25:
        target = 0.0
    elif t < 40:
        target = 12.0 * math.sin(2 * math.pi * 0.5 * (t - 25))
    else:
        target = 0.0
    return target


def sustained_lateral_g(t):
    """Gia tốc ngang kéo dài (giống lúc drone tăng tốc hoặc bị gió đẩy):
    góc thật vẫn bằng 0 nhưng gia tốc kế 'tưởng' là đang nghiêng."""
    if LATERAL_START <= t < LATERAL_END:
        return LATERAL_G
    return 0.0


def make_data(seed=SEED):
    rng = np.random.default_rng(seed)
    n = int(T_END / DT_CTRL)
    t = np.arange(n) * DT_CTRL

    # Góc thật: bám theo profile qua một khâu bậc hai (giống drone thật đổi
    # góc mất một khoảng thời gian chứ không nhảy tức thời)
    roll = np.zeros(n)
    rate = np.zeros(n)
    acc_ang = np.zeros(n)
    wn, zeta = 12.0, 0.8
    for k in range(1, n):
        target = true_roll_profile(t[k])
        a = wn * wn * (target - roll[k - 1]) - 2 * zeta * wn * rate[k - 1]
        rate[k] = rate[k - 1] + a * DT_CTRL
        roll[k] = roll[k - 1] + rate[k] * DT_CTRL
        acc_ang[k] = a

    # Gyro: tốc độ thật + bias (còn sót + trôi) + nhiễu
    bias = GYRO_BIAS_RESIDUAL + GYRO_BIAS_DRIFT * t
    gyro = rate + bias + rng.normal(0, GYRO_NOISE_DPS, n)

    # Gia tốc kế: trọng lực chiếu lên thân + gia tốc tiếp tuyến + rung
    r = np.radians(roll)
    # Gia tốc tiếp tuyến a = r * alpha (đổi ra g). Kịch bản: drone gắn trên giá
    # thử một trục (test rig), quay quanh trục roll, IMU lệch tâm IMU_OFFSET_M.
    lateral = IMU_OFFSET_M * np.radians(acc_ang) / 9.81
    lateral = lateral + np.array([sustained_lateral_g(x) for x in t])
    ay = np.sin(r) + lateral * np.cos(r) + rng.normal(0, ACC_NOISE_G, n)
    az = np.cos(r) - lateral * np.sin(r) + rng.normal(0, ACC_NOISE_G, n)
    ax = rng.normal(0, ACC_NOISE_G, n)
    return t, roll, gyro, ax, ay, az


def run_estimators(gyro, ax, ay, az, sigma_meas=3.0):
    n = len(gyro)
    est_acc = np.zeros(n)
    est_gyro = np.zeros(n)
    est_kf = np.zeros(n)
    gains = np.zeros(n)
    kf = Kalman1D(sigma_rate=1.0, sigma_meas=sigma_meas)
    g_int = 0.0
    for k in range(n):
        roll_acc, _ = acc_angles_deg(ax[k], ay[k], az[k])
        est_acc[k] = roll_acc
        g_int += DT_CTRL * gyro[k]
        est_gyro[k] = g_int
        est_kf[k] = kf.update(gyro[k], roll_acc)
        gains[k] = kf.gain
    return est_acc, est_gyro, est_kf, gains


def rmse(a, b):
    return float(np.sqrt(np.mean((a - b) ** 2)))


def main():
    t, roll, gyro, ax, ay, az = make_data()
    est_acc, est_gyro, est_kf, gains = run_estimators(gyro, ax, ay, az)

    print("=== Mô phỏng 1: Kalman 1D ước lượng góc roll ===")
    print(f"RMSE chỉ gia tốc kế : {rmse(est_acc, roll):6.2f} độ")
    print(f"RMSE chỉ gyro       : {rmse(est_gyro, roll):6.2f} độ "
          f"(sai số cuối {est_gyro[-1] - roll[-1]:+.1f} độ sau {T_END:.0f} s)")
    print(f"RMSE Kalman 1D      : {rmse(est_kf, roll):6.2f} độ")
    ev = (t >= LATERAL_START) & (t < LATERAL_END)
    print(f"Sai số lớn nhất trong lúc có gia tốc ngang {LATERAL_G} g: "
          f"gia tốc kế {np.max(np.abs(est_acc[ev] - roll[ev])):.1f} độ, "
          f"Kalman {np.max(np.abs(est_kf[ev] - roll[ev])):.1f} độ")

    k_ss, tau = kalman1d_steady_state()
    print(f"Độ lợi Kalman xác lập K = {k_ss:.5f}  (mô phỏng đo được {gains[-1]:.5f})")
    print(f"=> tương đương complementary filter alpha = {1 - k_ss:.5f}, "
          f"tau = {tau:.3f} s")

    # ---- Hình 1: so sánh ba cách ước lượng ----
    fig, axs = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    axs[0].plot(t, est_acc, color="0.75", lw=0.6, label="Chỉ gia tốc kế")
    axs[0].plot(t, est_gyro, color="tab:orange", lw=1.2, label="Chỉ tích phân gyro")
    axs[0].plot(t, est_kf, color="tab:blue", lw=1.4, label="Kalman 1D (firmware)")
    axs[0].plot(t, roll, "k--", lw=1.0, label="Góc thật")
    axs[0].set_ylabel("Góc roll (độ)")
    axs[0].legend(loc="lower left", ncol=2, fontsize=9)
    axs[0].grid(alpha=0.3)
    axs[0].set_title("So sánh các cách ước lượng góc roll")

    axs[1].plot(t, est_acc - roll, color="0.75", lw=0.6, label="Chỉ gia tốc kế")
    axs[1].plot(t, est_gyro - roll, color="tab:orange", lw=1.2, label="Chỉ tích phân gyro")
    axs[1].plot(t, est_kf - roll, color="tab:blue", lw=1.4, label="Kalman 1D")
    axs[1].axvspan(LATERAL_START, LATERAL_END, color="0.9")
    axs[1].set_ylabel("Sai số (độ)")
    axs[1].set_xlabel("Thời gian (s)")
    axs[1].set_ylim(-12, 12)
    axs[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "kalman_angle_compare.png"), dpi=150)

    # ---- Hình 2: ảnh hưởng của sigma_meas ----
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    zoom = (t > 4.5) & (t < 8.0)
    ev = (t >= LATERAL_START) & (t < LATERAL_END)
    print("\nẢnh hưởng của sigma_meas (độ tin vào gia tốc kế):")
    for sm, c in [(0.5, "tab:red"), (3.0, "tab:blue"), (15.0, "tab:green")]:
        _, _, e, _ = run_estimators(gyro, ax, ay, az, sigma_meas=sm)
        k_s, tau_s = kalman1d_steady_state(sigma_meas=sm)
        lbl = f"sigma_meas = {sm:g} độ (tau = {tau_s:.2f} s)"
        axs[0].plot(t[zoom], e[zoom], color=c, lw=1.2, label=lbl)
        axs[1].plot(t, e - roll, color=c, lw=0.8, label=lbl)
        print(f"  sigma_meas={sm:5.1f}: K={k_s:.5f}, tau={tau_s:6.3f} s, "
              f"RMSE={rmse(e, roll):.2f} độ, sai số max khi có gia tốc ngang "
              f"{np.max(np.abs(e[ev] - roll[ev])):.1f} độ")
    axs[0].plot(t[zoom], roll[zoom], "k--", lw=1.0, label="Góc thật")
    axs[0].set_title("Đáp ứng khi nghiêng 10 độ (phóng to)")
    axs[0].set_xlabel("Thời gian (s)")
    axs[0].set_ylabel("Góc roll (độ)")
    axs[0].legend(fontsize=8)
    axs[0].grid(alpha=0.3)
    axs[1].axvspan(LATERAL_START, LATERAL_END, color="0.9", label="Có gia tốc ngang")
    axs[1].legend(fontsize=7, loc="lower left")
    axs[1].set_title("Sai số ước lượng theo thời gian")
    axs[1].set_xlabel("Thời gian (s)")
    axs[1].set_ylabel("Sai số (độ)")
    axs[1].set_ylim(-10, 10)
    axs[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "kalman_angle_sigma_sweep.png"), dpi=150)

    # ---- Hình 3: độ lợi Kalman hội tụ ----
    fig, ax_ = plt.subplots(figsize=(7, 3.5))
    ax_.plot(t[:1500], gains[:1500], color="tab:blue")
    ax_.axhline(k_ss, color="k", ls="--", lw=0.8, label=f"K xác lập = {k_ss:.4f}")
    ax_.set_xlabel("Thời gian (s)")
    ax_.set_ylabel("Độ lợi Kalman K")
    ax_.set_title("Độ lợi Kalman hội tụ sau khởi động")
    ax_.legend()
    ax_.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "kalman_angle_gain.png"), dpi=150)
    print(f"\nĐã lưu hình vào {FIG_DIR}")


if __name__ == "__main__":
    main()
