"""
Các thuật toán của firmware KyThuatUAV_FC_level_1, viết lại bằng Python
để chạy mô phỏng.

Nguồn gốc: dự án ESP32_FC "Mạch bay ESP32 — Kỹ Thuật UAV",
Copyright (C) 2026 Nguyễn Văn Quý, giấy phép GPL-3.0.
Mỗi hàm dưới đây ghi rõ nó tương ứng với hàm nào trong mã C++ gốc.
Mình giữ nguyên công thức, hằng số và thứ tự tính toán để kết quả mô phỏng
phản ánh đúng hành vi của firmware.
"""

import math
from dataclasses import dataclass

# KyThuatUAV_FC_level_1.ino: #define DT_CTRL 0.002f  (vòng điều khiển 500 Hz)
DT_CTRL = 0.002


# ---------------------------------------------------------------------------
# 1. Ước lượng góc - imu_icm20602.ino
# ---------------------------------------------------------------------------

def acc_angles_deg(ax_g, ay_g, az_g):
    """Góc roll/pitch suy ra từ riêng gia tốc kế (imu_read_raw()).

    acc_roll  =  atan(ay / sqrt(ax^2 + az^2))
    acc_pitch = -atan(ax / sqrt(ay^2 + az^2))
    """
    roll = math.degrees(math.atan(ay_g / math.sqrt(ax_g * ax_g + az_g * az_g)))
    pitch = -math.degrees(math.atan(ax_g / math.sqrt(ay_g * ay_g + az_g * az_g)))
    return roll, pitch


class Kalman1D:
    """Bộ lọc Kalman một chiều ước lượng góc (imu_kalman_1d()).

    Trạng thái: góc (độ). Đầu vào dự đoán: tốc độ góc từ gyro (độ/s).
    Phép đo: góc tính từ gia tốc kế (độ).

    Firmware gốc dùng:
        sigma_rate  = 1 độ/s   (độ bất định của gyro dùng trong bước dự đoán)
        sigma_meas  = 3 độ     (độ bất định của góc từ gia tốc kế)
        phương sai ban đầu = 2^2
    """

    def __init__(self, sigma_rate=1.0, sigma_meas=3.0, var0=2.0 * 2.0, dt=DT_CTRL):
        self.state = 0.0
        self.var = var0
        self.q = (dt * sigma_rate) ** 2
        self.r = sigma_meas ** 2
        self.dt = dt
        self.gain = 0.0

    def update(self, rate_dps, measure_deg):
        # Dự đoán: tích phân gyro
        self.state += self.dt * rate_dps
        self.var += self.q
        # Hiệu chỉnh bằng góc từ gia tốc kế
        self.gain = self.var / (self.var + self.r)
        self.state += self.gain * (measure_deg - self.state)
        self.var = (1.0 - self.gain) * self.var
        return self.state


def kalman1d_steady_state(sigma_rate=1.0, sigma_meas=3.0, dt=DT_CTRL):
    """Độ lợi Kalman ở trạng thái xác lập, và hằng số thời gian của bộ lọc
    bù (complementary filter) tương đương.

    Khi P hội tụ, Kalman 1D trở thành:
        x_k = (1-K)(x_{k-1} + dt*w) + K*z
    tức là một complementary filter với alpha = 1-K, hằng số thời gian
    tau = dt*(1-K)/K.
    """
    q = (dt * sigma_rate) ** 2
    r = sigma_meas ** 2
    # Phương trình Riccati vô hướng: P- = P+ + q, P+ = P- r/(P- + r)
    # => P-^2 - q P- - q r = 0
    p_minus = (q + math.sqrt(q * q + 4 * q * r)) / 2
    k = p_minus / (p_minus + r)
    tau = dt * (1 - k) / k
    return k, tau


# ---------------------------------------------------------------------------
# 2. Gia tốc thẳng đứng hệ trái đất - control_task.ino
# ---------------------------------------------------------------------------

def acc_earth_z_g(ax_g, ay_g, az_g, roll_deg, pitch_deg):
    """Chiếu gia tốc thân máy lên trục thẳng đứng rồi trừ 1 g."""
    sr, cr = math.sin(math.radians(roll_deg)), math.cos(math.radians(roll_deg))
    sp, cp = math.sin(math.radians(pitch_deg)), math.cos(math.radians(pitch_deg))
    return -sp * ax_g + cp * sr * ay_g + cp * cr * az_g - 1.0


# ---------------------------------------------------------------------------
# 3. Kalman độ cao 2 trạng thái - altitude_kf.ino
# ---------------------------------------------------------------------------

class AltitudeKF:
    """S = [z (cm), vz (cm/s)]', u = gia tốc thẳng đứng (cm/s^2),
    phép đo M = độ cao baro (cm).

    Viết tay bằng số thực thay vì ma trận cho dễ đọc; các phép tính giống
    hệt alt_kf_update(): F = [[1, dt], [0, 1]], G = [dt^2/2, dt]',
    Q = G G' sigma_acc^2, H = [1, 0], R = sigma_baro^2.
    """

    def __init__(self, sigma_acc_cms2=4.0, sigma_baro_cm=30.0, dt=DT_CTRL):
        self.dt = dt
        g0, g1 = 0.5 * dt * dt, dt
        s2 = sigma_acc_cms2 ** 2
        self.q = [[g0 * g0 * s2, g0 * g1 * s2], [g1 * g0 * s2, g1 * g1 * s2]]
        self.r = sigma_baro_cm ** 2
        self.z = 0.0
        self.vz = 0.0
        self.p = [[0.0, 0.0], [0.0, 0.0]]
        self.k = (0.0, 0.0)

    def predict(self, acc_earth_z_g_value):
        dt = self.dt
        a = acc_earth_z_g_value * 981.0          # g -> cm/s^2
        self.z = self.z + dt * self.vz + 0.5 * dt * dt * a
        self.vz = self.vz + dt * a
        p = self.p
        # P = F P F' + Q
        p00 = p[0][0] + dt * (p[1][0] + p[0][1]) + dt * dt * p[1][1]
        p01 = p[0][1] + dt * p[1][1]
        p10 = p[1][0] + dt * p[1][1]
        p11 = p[1][1]
        self.p = [[p00 + self.q[0][0], p01 + self.q[0][1]],
                  [p10 + self.q[1][0], p11 + self.q[1][1]]]

    def correct(self, alt_meas_m):
        p = self.p
        l = p[0][0] + self.r                       # L = H P H' + R
        if l < 1e-6:
            return
        k0, k1 = p[0][0] / l, p[1][0] / l           # K = P H' / L
        innov = alt_meas_m * 100.0 - self.z         # m -> cm
        self.z += k0 * innov
        self.vz += k1 * innov
        # P = (I - K H) P
        self.p = [[(1 - k0) * p[0][0], (1 - k0) * p[0][1]],
                  [p[1][0] - k1 * p[0][0], p[1][1] - k1 * p[0][1]]]
        self.k = (k0, k1)

    def update(self, alt_meas_m, acc_earth_z_g_value):
        """Như firmware: predict và correct ở MỖI vòng 500 Hz."""
        self.predict(acc_earth_z_g_value)
        self.correct(alt_meas_m)


# ---------------------------------------------------------------------------
# 4. PID - pid.ino
# ---------------------------------------------------------------------------

@dataclass
class PidState:
    prev_error: float = 0.0
    integral: float = 0.0


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def pid_step(st, error, kp, ki, kd, i_limit, u_limit, dt=DT_CTRL):
    """PID rời rạc: tích phân hình thang, vi phân sai phân lùi,
    chặn khâu tích phân (anti-windup kiểu clamping) và chặn đầu ra."""
    p_term = kp * error
    st.integral += ki * (error + st.prev_error) * dt / 2.0
    st.integral = _clamp(st.integral, -i_limit, i_limit)
    d_term = kd * (error - st.prev_error) / dt
    u = _clamp(p_term + st.integral + d_term, -u_limit, u_limit)
    st.prev_error = error
    return u


def pid_step_climb(st, error, kp, ki, kd, i_limit, p_limit, dt=DT_CTRL):
    """PID trục thẳng đứng: chặn riêng khâu P, khâu I không được âm vì nó
    gánh phần ga treo máy (hover throttle)."""
    p_term = _clamp(kp * error, -p_limit, p_limit)
    st.integral += ki * (error + st.prev_error) * dt / 2.0
    st.integral = _clamp(st.integral, 0.0, i_limit)
    d_term = kd * (error - st.prev_error) / dt
    st.prev_error = error
    return p_term + st.integral + d_term


# Hệ số PID của firmware (khối CẤU HÌNH trong KyThuatUAV_FC_level_1.ino)
GAINS = {
    "rate_roll": dict(kp=0.5, ki=1.4, kd=0.03, i_limit=200.0, u_limit=400.0),
    "tilt_roll": dict(kp=10.0, ki=0.0, kd=0.0, i_limit=200.0, u_limit=400.0),
    "climb": dict(kp=3.0, ki=15.0, kd=0.0, i_limit=700.0, p_limit=200.0),
}

LIM_TILT_DEG = 20.0
ESC_IDLE = 800
ESC_MIN_ARMED = 900
ESC_MAX = 1600
