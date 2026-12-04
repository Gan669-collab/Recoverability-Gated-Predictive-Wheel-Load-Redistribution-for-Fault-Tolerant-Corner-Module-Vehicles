# Supplementary File S1

**Predictive Wheel-Load Redistribution after Single-Motor Torque Loss in Corner-Module Vehicles**

## Reproducing the prescribed-input benchmarks

In MATLAB, change the working folder to the extracted files and run the following commands.

```matlab
s = wheel_load_benchmarks();
disp(s.wheel_load);
disp(s.progression);
```

The function discretizes the 18-state linear vertical and actuator model in Equations (3) and (4) by exact zero-order hold at 10 ms. It starts at static equilibrium on a flat road. It uses the diagonal suspension command in Section 4.2 and the six time constants required for the range and sensitivity calculations. No controller optimization or random inputs enter this calculation.

| File or output | Quantity |
| --- | --- |
| `prescribed_wheel_load.csv` | Front-right actuator force, front-right load increments, and the range over four time constants in Table 2, followed by the Figure 7 RMS load difference in newtons. The Figure 7 calculation pools four wheels and two perturbations at each sampled time. |
| `prescribed_progression_delay.csv` | Longitudinal lag, spatial RMSE, time-indexed RMSE, and peak absolute time-indexed error for Figure 5. The calculation uses 1101 samples including both endpoints of the 11 s window. |
| `s.figure5` | The scheduled and delayed coordinates and the signed time-indexed lateral error at each sample. |

For example, the 50 ms front-right load increment is 450.94 N with a 15.9 ms actuator and 298.58 N with a 31.8 ms actuator. For the 0.20 s progression delay the time-indexed RMSE is 0.29691 m and its absolute peak is 0.60249 m.

## Closed-loop data

The following CSV files contain manuscript-level summaries. Tracking and work use complete, numerically valid runs, including those that exceeded a recovery limit. The recovery denominator includes every attempt. Decimals in the CSV files use points.

| File | Data and interpretation |
| --- | --- |
| `protocol.csv` | Reported settings for the controller, the primary maneuver, and the outcome definitions. The five scenarios within each P-ASR update are distinct from the 50 matched seeds used to compare controllers. |
| `table3_tracking_work_recovery.csv` | At work factor 0.35, the means of run-level RMSEs, median absolute mechanical work at the suspension ports, and outcome counts. The incomplete-or-invalid count equals attempts minus valid runs. The valid runs exceeding a limit equal valid runs minus recoveries. |
| `table3_paired_lateral_rmse.csv` | Mean within-seed difference in meters, calculated as comparator minus P-ASR, and its two-sided paired t interval at 95%. Each comparator has its own set of jointly valid runs. |
| `table3_update_timing.csv` | End-to-end wall-clock percentiles, maximum, event counts, and percentages of logged updates. A duration over 10 ms is a timing condition. A verified fallback and an unresolved update describe command outcomes. The published percentages are rounded. |
| `table4_secondary_maneuvers.csv` | Sine-with-dwell valid counts, mean peak absolute sideslip, and count meeting the 6° criterion across 20 attempts. The split-friction columns give the separate braking study’s attempt count and mean lane-deviation and deceleration measures. |
| `figure11_effectiveness.csv` | P-ASR double-lane-change recoveries for the nominal estimate, two additive biases, and a 100 ms delay at a true postfault effectiveness of 0.30. During the delay the estimate retains its pre-fault value. |

## Paired recovery outcomes

P-ASR recovered in 48 and the frozen-load comparator in 43 of the 50 matched attempts. From the two totals the number recovering under both controllers can be 41, 42, or 43. `recovery_pairings_compatible_with_margins.csv` enumerates these alternatives and their two-sided exact McNemar probabilities. Each row represents a possible pairing of the reported counts. The test conditions on the number of discordant pairs and uses a binomial success probability of 0.5.

To calculate the observed test from an original seed-level export, use one row for every attempted seed and the columns `seed`, `p_asr_recovered`, and `frozen_recovered`. Use 1 for recovery and 0 for every other outcome, including early termination. With a CSV in this format, run the command below, substituting the path to the export. The function validates the IDs and the two outcome columns and returns the four observed counts and the exact two-sided probability.

```matlab
paired_recovery('seed_outcomes.csv')
```
