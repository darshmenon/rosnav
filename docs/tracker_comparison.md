# Tracker comparison (offline, ideal unicycle)

10 runs per path and controller, control period 0.1 s, goal tolerance 0.15 m, limit 60 s, v <= 0.5 m/s, |w| <= 1.5 rad/s. Start pose perturbed per run (seeds 0-9).
XTE = distance to the path polyline; heading error = against the path tangent at the nearest point. The start offset is up to 0.2 m, so XTE max is mostly that offset; the column after 3 s shows the tracking itself. XTE mean and heading mean are averaged over runs, max columns are the worst run. Time to goal is the median over the runs that reached it. dv/dw are the largest command change in one control step. Solve time is one controller call, pooled over all steps.
Machine: x86_64, Python 3.10.12, numpy 1.26.4, load average 8.9 at the end of the run.

| Path | Controller | Reached | XTE mean (m) | XTE max (m) | XTE max after 3 s (m) | Heading err mean (deg) | Heading err max (deg) | Time to goal, median (s) | Max abs dv per step (m/s) | Max abs dw per step (rad/s) | Solve median (ms) | Solve p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| straight | pid_goal | 10/10 | 0.047 | 0.186 | 0.157 | 1.1 | 12.7 | 13.3 | 0.458 | 0.702 | 0.004 | 0.010 |
| straight | pid_carrot | 10/10 | 0.009 | 0.177 | 0.033 | 1.0 | 14.6 | 20.4 | 0.282 | 1.195 | 0.040 | 0.081 |
| straight | lqr | 10/10 | 0.010 | 0.177 | 0.030 | 0.9 | 15.0 | 18.1 | 0.100 | 0.300 | 0.182 | 1.030 |
| straight | mpc | 10/10 | 0.015 | 0.177 | 0.063 | 1.0 | 15.4 | 17.1 | 0.100 | 0.300 | 4.336 | 9.059 |
| s_curve | pid_goal | 10/10 | 0.401 | 0.852 | 0.852 | 32.1 | 41.4 | 14.1 | 0.088 | 1.500 | 0.005 | 0.009 |
| s_curve | pid_carrot | 10/10 | 0.032 | 0.177 | 0.056 | 2.5 | 15.4 | 25.6 | 0.299 | 1.140 | 0.039 | 0.087 |
| s_curve | lqr | 10/10 | 0.023 | 0.177 | 0.045 | 1.8 | 15.0 | 24.1 | 0.100 | 0.300 | 0.175 | 1.083 |
| s_curve | mpc | 10/10 | 0.018 | 0.177 | 0.072 | 1.5 | 15.3 | 20.1 | 0.100 | 0.300 | 4.325 | 12.840 |
| tight_turn | pid_goal | 10/10 | 0.539 | 1.243 | 1.243 | 41.3 | 62.3 | 9.4 | 0.233 | 1.500 | 0.008 | 0.016 |
| tight_turn | pid_carrot | 10/10 | 0.033 | 0.177 | 0.133 | 4.9 | 24.6 | 18.5 | 0.282 | 1.195 | 0.041 | 0.116 |
| tight_turn | lqr | 10/10 | 0.023 | 0.177 | 0.067 | 2.9 | 15.0 | 16.6 | 0.100 | 0.300 | 0.188 | 1.268 |
| tight_turn | mpc | 10/10 | 0.027 | 0.177 | 0.063 | 3.1 | 15.4 | 14.4 | 0.100 | 0.300 | 4.662 | 15.709 |
