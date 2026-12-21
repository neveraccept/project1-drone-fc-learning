"""So kết quả thuật toán C++ (LearnFC) với bản Python của mô phỏng.

Chạy từ thư mục firmware/tests:
    g++ -std=c++17 -O2 -I../LearnFC test_algorithms.cpp -o test_algorithms
    ./test_algorithms > cpp.csv
    python compare_with_python.py cpp.csv
Cần file simulation/fc_algorithms.py (đường dẫn ../../simulation).
"""
import csv
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "simulation"))
from fc_algorithms import Kalman1D, AltitudeKF, PidState, pid_step, pid_step_climb  # noqa: E402


def input_a(k): return 30.0 * math.sin(0.004 * k) + 3.0 * math.sin(0.37 * k)
def input_b(k): return 10.0 * math.cos(0.003 * k) + 2.0 * math.sin(1.3 * k)


kf, alt = Kalman1D(), AltitudeKF()
rate, climb = PidState(), PidState()
py = {}
for k in range(5000):
    a = kf.update(input_a(k), input_b(k))
    alt.update(0.01 * input_b(k), 0.05 * math.sin(0.01 * k))
    u1 = pid_step(rate, input_a(k) - input_b(k), 0.5, 1.4, 0.03, 200.0, 400.0)
    u2 = pid_step_climb(climb, input_b(k) * 5.0 - input_a(k), 3.0, 15.0, 0.0, 700.0, 200.0)
    if k % 50 == 0:
        py[k] = (a, alt.z, alt.vz, u1, u2)

names = ["angle", "z", "vz", "u_rate", "u_climb"]
worst = {n: 0.0 for n in names}
with open(sys.argv[1]) as f:
    for row in csv.DictReader(f):
        k = int(row["k"])
        for i, n in enumerate(names):
            worst[n] = max(worst[n], abs(float(row[n]) - py[k][i]))

print("Sai lệch lớn nhất giữa C++ (float) và Python (double):")
ok = True
for n in names:
    flag = worst[n] < 1e-2
    ok &= flag
    print(f"  {n:8s} {worst[n]:.2e}  {'OK' if flag else 'LECH'}")
sys.exit(0 if ok else 1)
