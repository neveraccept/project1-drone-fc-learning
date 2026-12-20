"""
Mô phỏng 2 - Kalman độ cao 2 trạng thái (altitude_kf.ino).

Kết hợp độ cao từ BMP388 (50 Hz, nhiễu) với gia tốc thẳng đứng từ IMU
(500 Hz, có bias) để ước lượng độ cao z và tốc độ lên xuống vz.

Ba thí nghiệm:
  A. Bộ lọc của firmware (predict + correct mỗi vòng 500 Hz) so với
     baro thô và với vz tính bằng đạo hàm baro.
  B. Kiểm chứng ghi chú trong altitude_kf.ino: nếu chỉ correct khi baro có
     mẫu mới (50 Hz) mà giữ nguyên sigma, vz sẽ bám kém / trôi.
  C. Ảnh hưởng của bias gia tốc kế lên vz.

Chạy:  python sim_kalman_altitude.py
"""

import os

import matplotlib.pyplot as plt
import numpy as np

from fc_algorithms import DT_CTRL, AltitudeKF

FIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
os.makedirs(FIG_DIR, exist_ok=True)

# ---------------------------------------------------------------------------
# Giả thiết mô phỏng
# ---------------------------------------------------------------------------
T_END = 40.0
BARO_PERIOD = 0.02          # BMP388 cấu hình ODR 50 Hz
BARO_NOISE_CM = 10.0        # datasheet: ~0.9 Pa rms ở OSR x8 + IIR 3 (~7.5 cm), cộng thêm nhiễu luồng gió
ACC_NOISE_G = 0.02          # nhiễu gia tốc thẳng đứng sau DLPF (g)
ACC_BIAS_G = 0.0           # bias gia tốc thẳng đứng (g); thí nghiệm C mới cho khác 0
SEED = 2


def true_altitude(t):
    """Độ cao thật (cm): đứng yên, lên 2 m với 50 cm/s, giữ, rồi hạ xuống 1 m."""
    v = 50.0
    if t < 5:
        return 0.0, 0.0
    if t < 9:
        return v * (t - 5), v
    if t < 20:
        return 200.0, 0.0
    if t < 22:
        return 200.0 - v * (t - 20), -v
    return 100.0, 0.0


def make_data(acc_bias_g=ACC_BIAS_G, seed=SEED):
    rng = np.random.default_rng(seed)
    n = int(T_END / DT_CTRL)
    t = np.arange(n) * DT_CTRL
    z_cmd = np.array([true_altitude(x)[0] for x in t])

    # Làm mượt quỹ đạo để có gia tốc hữu hạn (khâu bậc hai)
    z = np.zeros(n)
    vz = np.zeros(n)
    az = np.zeros(n)
    wn, zeta = 4.0, 1.0
    for k in range(1, n):
        a = wn * wn * (z_cmd[k] - z[k - 1]) - 2 * zeta * wn * vz[k - 1]
        az[k] = a
        vz[k] = vz[k - 1] + a * DT_CTRL
        z[k] = z[k - 1] + vz[k] * DT_CTRL

    acc_meas_g = az / 981.0 + acc_bias_g + rng.normal(0, ACC_NOISE_G, n)

    # Baro: lấy mẫu 50 Hz, giữ nguyên giá trị giữa hai mẫu (firmware đọc biến
    # shared_baro_alt_m mới nhất ở mỗi vòng 500 Hz)
    baro_m = np.zeros(n)
    baro_new = np.zeros(n, dtype=bool)
    step = int(round(BARO_PERIOD / DT_CTRL))
    last = 0.0
    for k in range(n):
        if k % step == 0:
            last = (z[k] + rng.normal(0, BARO_NOISE_CM)) / 100.0
            baro_new[k] = True
        baro_m[k] = last
    return t, z, vz, acc_meas_g, baro_m, baro_new


def run_kf(acc_g, baro_m, baro_new, correct_every_loop=True,
           sigma_acc=4.0, sigma_baro=30.0):
    kf = AltitudeKF(sigma_acc_cms2=sigma_acc, sigma_baro_cm=sigma_baro)
    n = len(acc_g)
    z_est = np.zeros(n)
    v_est = np.zeros(n)
    k_gain = np.zeros((n, 2))
    for k in range(n):
        kf.predict(acc_g[k])
        if correct_every_loop or baro_new[k]:
            kf.correct(baro_m[k])
        z_est[k], v_est[k] = kf.z, kf.vz
        k_gain[k] = kf.k
    return z_est, v_est, k_gain


def rmse(a, b):
    return float(np.sqrt(np.mean((a - b) ** 2)))


def main():
    t, z, vz, acc_g, baro_m, baro_new = make_data()
    baro_cm = baro_m * 100.0

    # vz bằng đạo hàm baro (chỉ tại thời điểm có mẫu mới) - cách "ngây thơ"
    idx = np.where(baro_new)[0]
    vz_diff = np.interp(t, t[idx][1:], np.diff(baro_cm[idx]) / BARO_PERIOD)

    z_fw, v_fw, k_fw = run_kf(acc_g, baro_m, baro_new, correct_every_loop=True)
    z_50, v_50, _ = run_kf(acc_g, baro_m, baro_new, correct_every_loop=False)
    # Bản "đúng lý thuyết" như ghi chú gợi ý: correct 50 Hz nhưng tăng sigma acc ~3 lần
    z_50b, v_50b, _ = run_kf(acc_g, baro_m, baro_new, correct_every_loop=False,
                             sigma_acc=12.0)

    print("=== Mô phỏng 2: Kalman độ cao ===")
    print(f"RMSE độ cao  - baro thô       : {rmse(baro_cm, z):6.2f} cm")
    print(f"RMSE độ cao  - KF firmware    : {rmse(z_fw, z):6.2f} cm")
    print(f"RMSE vz      - đạo hàm baro   : {rmse(vz_diff, vz):6.2f} cm/s")
    print(f"RMSE vz      - KF firmware    : {rmse(v_fw, vz):6.2f} cm/s")
    print(f"Độ lợi Kalman xác lập (firmware): K_z = {k_fw[-1, 0]:.5f}, "
          f"K_vz = {k_fw[-1, 1]:.5f} 1/s")
    print("\nThí nghiệm B - tần số correct:")
    print(f"  correct 500 Hz, sigma_acc=4  : RMSE z {rmse(z_fw, z):6.2f} cm, vz {rmse(v_fw, vz):6.2f} cm/s")
    print(f"  correct  50 Hz, sigma_acc=4  : RMSE z {rmse(z_50, z):6.2f} cm, vz {rmse(v_50, vz):6.2f} cm/s")
    print(f"  correct  50 Hz, sigma_acc=12 : RMSE z {rmse(z_50b, z):6.2f} cm, vz {rmse(v_50b, vz):6.2f} cm/s")

    # ---- Hình 1: độ cao và vận tốc ----
    fig, axs = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    axs[0].plot(t, baro_cm, color="0.75", lw=0.6, label="Baro BMP388 (50 Hz)")
    axs[0].plot(t, z_fw, color="tab:blue", lw=1.4, label="KF độ cao (firmware)")
    axs[0].plot(t, z, "k--", lw=1.0, label="Độ cao thật")
    axs[0].set_ylabel("Độ cao (cm)")
    axs[0].legend(fontsize=9)
    axs[0].grid(alpha=0.3)
    axs[0].set_title("Ước lượng độ cao và tốc độ lên xuống")
    axs[1].plot(t, vz_diff, color="0.75", lw=0.6, label="Đạo hàm baro")
    axs[1].plot(t, v_fw, color="tab:blue", lw=1.4, label="KF vz (firmware)")
    axs[1].plot(t, vz, "k--", lw=1.0, label="vz thật")
    axs[1].set_ylim(-150, 150)
    axs[1].set_ylabel("vz (cm/s)")
    axs[1].set_xlabel("Thời gian (s)")
    axs[1].legend(fontsize=9)
    axs[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "kalman_altitude.png"), dpi=150)

    # ---- Hình 2: tần số correct ----
    fig, axs = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for zz, vv, c, lbl in [
        (z_fw, v_fw, "tab:blue", "Correct 500 Hz, sigma_acc = 4 (firmware)"),
        (z_50, v_50, "tab:red", "Correct 50 Hz, sigma_acc = 4"),
        (z_50b, v_50b, "tab:green", "Correct 50 Hz, sigma_acc = 12"),
    ]:
        axs[0].plot(t, zz - z, color=c, lw=1.0, label=lbl)
        axs[1].plot(t, vv - vz, color=c, lw=1.0, label=lbl)
    axs[0].set_ylabel("Sai số z (cm)")
    axs[0].legend(fontsize=8)
    axs[0].grid(alpha=0.3)
    axs[0].set_title("Ảnh hưởng của tần số correct lên KF độ cao")
    axs[1].set_ylabel("Sai số vz (cm/s)")
    axs[1].set_xlabel("Thời gian (s)")
    axs[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "kalman_altitude_correct_rate.png"), dpi=150)

    # ---- Thí nghiệm C: bias gia tốc ----
    print("\nThí nghiệm C - bias gia tốc thẳng đứng:")
    fig, ax_ = plt.subplots(figsize=(10, 3.8))
    for b, c in [(0.0, "tab:green"), (0.005, "tab:blue"), (0.02, "tab:red")]:
        t2, z2, vz2, acc2, baro2, new2 = make_data(acc_bias_g=b)
        _, v2, _ = run_kf(acc2, baro2, new2)
        mean_err = float(np.mean(v2[t2 > 25] - vz2[t2 > 25]))
        print(f"  bias {b:.3f} g ({b * 981:5.1f} cm/s^2): sai số vz trung bình "
              f"khi đứng yên = {mean_err:+6.2f} cm/s")
        ax_.plot(t2, v2 - vz2, color=c, lw=0.9,
                 label=f"bias = {b:.3f} g ({b * 981:.0f} cm/s²)")
    ax_.set_xlabel("Thời gian (s)")
    ax_.set_ylabel("Sai số vz (cm/s)")
    ax_.set_title("Bias gia tốc kế làm lệch tốc độ lên xuống ước lượng")
    ax_.legend(fontsize=8)
    ax_.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "kalman_altitude_acc_bias.png"), dpi=150)
    print(f"\nĐã lưu hình vào {FIG_DIR}")


if __name__ == "__main__":
    main()
