# Controller test (cmd_pos / cmd_vel) on the real firmware in Gazebo

Odometry fed to the controller: **gazebo**. Judged on Gazebo's ground truth. Run: control_args = default, drift = on

| test | check | measured | limit | result |
|---|---|---|---|---|
| setpoints ignored while disarmed | rpty messages with a non-zero stick | 0.000 | <= 0.000 | PASS |
| arm and take off | arm service succeeded | 1.000 | <= 1.000 | PASS |
| arm and take off | take_off accepted | 1.000 | <= 1.000 | PASS |
| arm and take off | reached 0.9 m within 25 s | 1.000 | <= 1.000 | PASS |
| arm and take off | take-off goes straight up: largest stray from the start x, y | 0.047 m | <= 0.080 m | PASS |
| step +x 0.5 m | rise 90 % | 2.106 s | <= 4.000 s | PASS |
| step +x 0.5 m | overshoot | 0.007 m | <= 0.080 m | PASS |
| step +x 0.5 m | settling (+-4 cm) | 6.056 s | <= 10.000 s | PASS |
| step +x 0.5 m | steady error | 0.000 m | <= 0.050 m | PASS |
| step +x 0.5 m | sideways deviation | 0.016 m | <= 0.100 m | PASS |
| step +x 0.5 m | peak speed (cap x 1.25) | 0.345 m/s | <= 1.250 m/s | PASS |
| step -x 0.5 m | rise 90 % | 2.086 s | <= 4.000 s | PASS |
| step -x 0.5 m | overshoot | 0.026 m | <= 0.080 m | PASS |
| step -x 0.5 m | settling (+-4 cm) | 2.156 s | <= 10.000 s | PASS |
| step -x 0.5 m | steady error | 0.005 m | <= 0.050 m | PASS |
| step -x 0.5 m | sideways deviation | 0.017 m | <= 0.100 m | PASS |
| step -x 0.5 m | peak speed (cap x 1.25) | 0.352 m/s | <= 1.250 m/s | PASS |
| step +y 0.5 m | rise 90 % | 1.826 s | <= 4.000 s | PASS |
| step +y 0.5 m | overshoot | 0.030 m | <= 0.080 m | PASS |
| step +y 0.5 m | settling (+-4 cm) | 1.876 s | <= 10.000 s | PASS |
| step +y 0.5 m | steady error | 0.019 m | <= 0.050 m | PASS |
| step +y 0.5 m | sideways deviation | 0.043 m | <= 0.100 m | PASS |
| step +y 0.5 m | peak speed (cap x 1.25) | 0.388 m/s | <= 1.250 m/s | PASS |
| step -y 0.5 m | rise 90 % | 2.036 s | <= 4.000 s | PASS |
| step -y 0.5 m | overshoot | 0.000 m | <= 0.080 m | PASS |
| step -y 0.5 m | settling (+-4 cm) | 6.846 s | <= 10.000 s | PASS |
| step -y 0.5 m | steady error | 0.036 m | <= 0.050 m | PASS |
| step -y 0.5 m | sideways deviation | 0.026 m | <= 0.100 m | PASS |
| step -y 0.5 m | peak speed (cap x 1.25) | 0.356 m/s | <= 1.250 m/s | PASS |
| diagonal step 0.4 m, 0.4 m (speed limit) | rise 90 % | 1.866 s | <= 4.000 s | PASS |
| diagonal step 0.4 m, 0.4 m (speed limit) | overshoot | 0.039 m | <= 0.080 m | PASS |
| diagonal step 0.4 m, 0.4 m (speed limit) | settling (+-4 cm) | 1.936 s | <= 10.000 s | PASS |
| diagonal step 0.4 m, 0.4 m (speed limit) | steady error | 0.005 m | <= 0.050 m | PASS |
| diagonal step 0.4 m, 0.4 m (speed limit) | sideways deviation | 0.046 m | <= 0.100 m | PASS |
| diagonal step 0.4 m, 0.4 m (speed limit) | peak speed (cap x 1.25) | 0.422 m/s | <= 1.250 m/s | PASS |
| diagonal back | rise 90 % | 2.076 s | <= 4.000 s | PASS |
| diagonal back | overshoot | 0.034 m | <= 0.080 m | PASS |
| diagonal back | settling (+-4 cm) | 2.166 s | <= 10.000 s | PASS |
| diagonal back | steady error | 0.009 m | <= 0.050 m | PASS |
| diagonal back | sideways deviation | 0.048 m | <= 0.100 m | PASS |
| diagonal back | peak speed (cap x 1.25) | 0.399 m/s | <= 1.250 m/s | PASS |
| z step +0.3 m | rise 90 % | 3.056 s | <= 4.000 s | PASS |
| z step +0.3 m | overshoot | 0.020 m | <= 0.100 m | PASS |
| z step +0.3 m | settling (+-5 cm) | 2.776 s | <= 8.000 s | PASS |
| z step +0.3 m | steady error | 0.012 m | <= 0.050 m | PASS |
| z step -0.3 m | rise 90 % | 2.686 s | <= 4.000 s | PASS |
| z step -0.3 m | overshoot | 0.038 m | <= 0.100 m | PASS |
| z step -0.3 m | settling (+-5 cm) | 2.496 s | <= 8.000 s | PASS |
| z step -0.3 m | steady error | 0.000 m | <= 0.050 m | PASS |
| yaw step +0.6 rad | rise 90 % | 1.476 s | <= 4.000 s | PASS |
| yaw step +0.6 rad | overshoot | 0.000 rad | <= 0.150 rad | PASS |
| yaw step +0.6 rad | settling (+-0.05 rad) | 1.576 s | <= 8.000 s | PASS |
| yaw step +0.6 rad | steady error | 0.002 rad | <= 0.060 rad | PASS |
| yaw step -0.6 rad | rise 90 % | 1.436 s | <= 4.000 s | PASS |
| yaw step -0.6 rad | overshoot | 0.001 rad | <= 0.150 rad | PASS |
| yaw step -0.6 rad | settling (+-0.05 rad) | 1.536 s | <= 8.000 s | PASS |
| yaw step -0.6 rad | steady error | 0.000 rad | <= 0.060 rad | PASS |
| yaw across +-pi (+3.0 -> -3.0 rad) | rotation beyond the short way | 0.016 rad | <= 0.400 rad | PASS |
| yaw across +-pi (+3.0 -> -3.0 rad) | steady error | 0.002 rad | <= 0.060 rad | PASS |
| cmd_vel +x 0.25 m/s | mean speed error | 0.043 m/s | <= 0.070 m/s | PASS |
| cmd_vel +x 0.25 m/s | sideways drift | 0.179 m | <= 0.200 m | PASS |
| cmd_vel +x 0.25 m/s | altitude change | 0.049 m | <= 0.080 m | PASS |
| cmd_vel +x 0.25 m/s | time to stop (<0.05 m/s) after the last command | 1.116 s | <= 3.500 s | PASS |
| cmd_vel +x 0.25 m/s | braking distance | 0.211 m | <= 0.600 m | PASS |
| cmd_vel +x 0.25 m/s | drift while holding afterwards | 0.029 m | <= 0.060 m | PASS |
| cmd_vel -y 0.25 m/s | mean speed error | 0.015 m/s | <= 0.070 m/s | PASS |
| cmd_vel -y 0.25 m/s | sideways drift | 0.104 m | <= 0.200 m | PASS |
| cmd_vel -y 0.25 m/s | altitude change | 0.031 m | <= 0.080 m | PASS |
| cmd_vel -y 0.25 m/s | time to stop (<0.05 m/s) after the last command | 1.126 s | <= 3.500 s | PASS |
| cmd_vel -y 0.25 m/s | braking distance | 0.226 m | <= 0.600 m | PASS |
| cmd_vel -y 0.25 m/s | drift while holding afterwards | 0.019 m | <= 0.060 m | PASS |
| safety and landing | largest roll / pitch stick deviation over the flight | 89.000 us | <= 180 us | PASS |
| safety and landing | controller/release gives all sticks 0 | 1.000 | <= 1.000 | PASS |
| safety and landing | land accepted and landed | 1.000 | <= 1.000 | PASS |

**74 of 74 checks passed.**
