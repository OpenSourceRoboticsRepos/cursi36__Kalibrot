---
venue: IROS
year: 2021
repo: cursi36__Kalibrot
url: https://github.com/cursi36/Kalibrot
commit: 235ddf8
paper: "Kalibrot: A Simple-To-Use Matlab Package for Robot Kinematic Calibration"
languages: MATLAB (run with GNU Octave 8.4)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/patch_octave.py, docker/run_kuka_real.m, docker/run_sim_tests.m, docker/shims/{optimoptions,mse,sgtitle}.m
base_image: ubuntu:24.04
gpu_required: "no"
data: bundled (RealRobotsData KUKA LBR iiwa 14, 63500 Vicon samples; simulated tests/*.mat)
demo: Octave runs the bundled 3R/Stanford/KUKA simulated calibrations (pinv+qp) and calibrates the real KUKA iiwa dataset (80/20 split), comparing per-axis MSE with Table II of the paper
run_command: docker build --progress=plain -t osrr/cursi36__kalibrot:demo . && docker run --rm --name osrr_kalibrot osrr/cursi36__kalibrot:demo
result: success
result_detail: Real KUKA test MSE x/y/z (mm^2) pinv 1.62/0.16/0.07, qp 1.62/0.17/0.08 vs paper 1.59/0.16/0.07 and 1.59/0.17/0.07; initial model 21.3/5.92/1468 vs paper 21.6/5.94/1469; 3 sim tests converge to noise level
fixes: Octave instead of MATLAB; quadprog from octave-optim plus optimoptions/mse shims; MATLAB string-class "a"+num2str and == "pinv" rewritten in an image copy; Symbolic-Toolbox model in RobotKinematics constructor skipped (unused by calibration); plotting disabled (needs Corke Robotics Toolbox); MaxIter capped (LM stop test can never fire); training fit subsampled 1/10 for Octave speed; no upstream script for RealRobotsData, wrote one
image_size: 977 MB
build_minutes: 1
work_minutes: 60
date: "2026-12-06"
---

## Summary

Kalibrot is a MATLAB package that identifies robot DH parameters from joint values and measured
end-effector poses, with a damped Gauss-Newton loop, analytic derivatives, and two step solvers
(pseudo-inverse and bounded QP). MATLAB is not available, so I run it in GNU Octave 8.4 with the
`optim` package (`quadprog`). The upstream sources are copied into the image and patched there
for Octave; tracked files are unchanged. The demo runs the bundled simulated tests. It then
calibrates the bundled real KUKA LBR iiwa 14 dataset (63500 Vicon samples) and reproduces the
paper's Table II closely. Initial-model test MSE: 21.3 / 5.92 / 1468 mm^2 (paper: 21.6 / 5.94 / 1469).
Calibrated test MSE: pinv 1.62 / 0.16 / 0.07, qp 1.62 / 0.17 / 0.08 (paper: 1.59 / 0.16 / 0.07 and 1.59 / 0.17 / 0.07).
Result: `[demo] RESULT: PASS`. CPU-only; no GPU involved at all.

## Repository

- `Calibrate.m` -> `getModel.m` (LM loop, rank/base-parameter analysis, `quadprog`), `RobotKinematics.m`
  (classdef: `getPoseNum`, `getKineDeriv_Ana`; constructor also builds an unused symbolic model),
  `AnalyzeData.m`, `rsqrd.m`, `VisualizeResults.m` (Peter Corke Robotics Toolbox `SerialLink`).
- `tests/Calibration_{3r,Stanford,Kuka}.m` with noisy simulated `.mat` data.
- `RealRobotsData/KUKA_IIWA_LBR14/`: `Q_KUKA.txt` (63500x7), `P_KUKA.txt` (63500x3, m) and the
  authors' calibrated `DH_params_pinv.mat`, `DH_params_qp.mat`. The repo has no script that uses this data.
- MATLAB toolboxes used: Optimization (quadprog, optimoptions), Symbolic Math (constructor only),
  Deep Learning (`mse`), Robotics Toolbox (plots).

## Steps

1. Read the README, the code and the paper (from kormushev.com; there is no arXiv version). Table II: per-axis
   MSE on an 80/20 train/test split of the real KUKA data. Table IIIa: the initial DH is the KUKA iiwa 7 nominal model,
   the same values as `DH_real` in `tests/Calibration_Kuka.m`.
2. Octave incompatibilities found by reading the code:
   - `disp("Initial err = "+num2str(err))`: in Octave `"..."` is a char array, so `+` does numeric addition and fails
     with a nonconformant-arguments error.
   - `solver == "pinv"` is the same issue.
   - The `RobotKinematics` constructor calls `sym(...)` and `jacobian` (Symbolic Toolbox). It would need the
     Octave symbolic package (SymPy) and would be very slow for 7 DOF. The result is only used by the
     `getPose`/`getDerivs` methods, and calibration never calls them.
   - `optimoptions` and `mse` are missing in Octave.
   - `VisualizeResults` needs `SerialLink` and `sgtitle`.

   Fix: `docker/patch_octave.py` rewrites a copy in `/opt/kalibrot` at build time:
   - `disp([..])` concatenation and `strcmp` comparisons;
   - the symbolic block is guarded by `KALIBROT_SYMBOLIC`;
   - the tests return their results and have `Visualize{1}=false`.

   Shims for `optimoptions`, `mse` and `sgtitle` go in `docker/shims`.
3. Build (ubuntu:24.04, apt `octave octave-optim`; optim 1.6.2 provides `quadprog.m`): first try, about 1 min.
4. First 3R test run: it reached the noise floor (err 0.02547) by iteration 2 but kept iterating.
   The cause is in `getModel.m`: when the error rises, lambda is multiplied by 10 but clamped at 1e3, while the stop test needs
   `lambda >= 1e6`. A converged run therefore spins until `MaxIter=1000`. In Octave this costs about 1 s per iteration for 3R
   and about 4.5 ms per sample per iteration for 7 DOF (measured: `getKineDeriv_Ana` 4.0 ms, `getPoseNum` 0.43 ms).
   Fix in the demo only: MaxIter is capped (`KALIBROT_MAXITER`, default 30), and the demo reports the iteration at which
   the best cost was reached ("conv@k").
5. Wrote `docker/run_kuka_real.m`:
   - random 80/20 split (seed 0);
   - initial DH = iiwa 7 nominal; QP bounds = `Limits` from `tests/Calibration_Kuka.m`;
   - fit on every 10th training point (5080 samples, for Octave speed);
   - evaluate on all 50800 train and 12700 test points.

   Also wrote `docker/run_sim_tests.m` and `docker/run_demo.sh` (PASS if the test MSE on every axis is at most 2x the paper + 0.1 mm^2).
6. Ran the real-data and simulated parts in parallel containers. Host load average was 6-9 (other replications running).
   The real part took about 15 min and all three simulated tests about 44 min. The default run uses only 3R and Stanford, about 14 min.
7. Fixed a bash brace-expansion bug in `SIM_TESTS` handling and an output filter that hid matrix rows. Re-ran the 3R test: OK.

## Result

Real KUKA LBR iiwa 14 (`docker run --rm -e SKIP_SIM=1 osrr/cursi36__kalibrot:demo`, load avg ~7-9):

```
[demo] KUKA real data: 63500 points, train 50800 (fit on 5080), test 12700
[demo] initial model MSE (mm^2)  train x/y/z = 21.74 5.96 1467.98 | test = 21.29 5.92 1468.26
[demo] pinv: converged at iter 20 (ran 29), 741 s; MSE (mm^2) train x/y/z = 1.63 0.17 0.07 | test = 1.62 0.16 0.07
[demo] qp  : converged at iter 3 (ran 6), 141 s; MSE (mm^2) train x/y/z = 1.63 0.17 0.08 | test = 1.62 0.17 0.08
[demo] authors' bundled DH_params_pinv.mat test MSE = 1.62 0.16 25.07 ; DH_params_qp.mat = 1.61 0.17 25.13
[demo] max |DH ours - authors| (angles mod 2pi): pinv 0.02635, qp 0.0179
[demo] paper Table II (mm^2): QP train 1.63 0.17 0.07 test 1.59 0.17 0.07 ; Pinv train 1.63 0.16 0.06 test 1.59 0.16 0.07 ; initial test 21.6 5.94 1469
[demo] RESULT: PASS
```

Calibrated DH values match the paper's Table IIIb and the bundled .mat files to about 1e-3 for most entries (for example d3 0.4239, d5 0.4020, d7 0.1270).
The exception is d1: we get 0.3512 m, while the authors (and Table IIIb) have 0.3562 m. A 5 mm z offset explains why the authors'
bundled parameters give 25 mm^2 z-MSE on the bundled data. The released `P_KUKA.txt` probably has a slightly different base
z reference from the one the authors used. Our fit absorbs it and reaches the paper's z-MSE (0.07 mm^2).

Simulated tests (MaxIter 30; data are the noisy `_3` sets; `max|dDH|` = largest error against the true DH):

```
[demo] Calibration_3r         pinv: conv@2/29 it, mse=[0.01 0.0097 0.0029 0.0027 ] max|dDH|=0.0897 ; qp: conv@2/29 it, ... max|dDH|=0.0873 (43 s)
[demo] Calibration_Stanford   pinv: conv@13/29 it, mse=[0.0099 0.0097 0.0095 0.021 0.012 0.028 0.0051 ] max|dDH|=2.33 ; qp: conv@1/29 it, mse=[... 0.048 0.014 0.053 0.01] max|dDH|=0.102 (797 s)
[demo] Calibration_Kuka       pinv: conv@29/29 it, mse=[0.01 0.0098 0.01 ] max|dDH|=6.28 ; qp: conv@1/29 it, mse=[0.01 0.0098 0.01 ] max|dDH|=0.0159 (1821 s)
```

All runs fit to the noise level (position MSE about 0.01). As the paper reports for the Stanford arm, the QP solver with bounds
recovers the true DH much better than pinv. Without bounds, pinv drifts into equivalent or poorly identifiable parameter combinations:
θ2 for Stanford, and θ6/α6/d7 for KUKA (6.28 is a 2π wrap of θ1).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/cursi36__Kalibrot.git
cd cursi36__Kalibrot
docker build --progress=plain -t osrr/cursi36__kalibrot:demo .
docker run --rm --name osrr_kalibrot osrr/cursi36__kalibrot:demo                 # 3R + Stanford sims + real KUKA, ~30 min
docker run --rm -e SKIP_SIM=1 osrr/cursi36__kalibrot:demo                        # real KUKA only, ~15 min
docker run --rm -e SIM_TESTS="{'Calibration_3r','Calibration_Stanford','Calibration_Kuka'}" osrr/cursi36__kalibrot:demo
docker run --rm -e SKIP_SIM=1 -e KALIBROT_SUBSAMPLE=1 osrr/cursi36__kalibrot:demo   # fit on all 50800 points (~4 min/iteration)
```

Build log: `/data/ecervera/replication_scratch/cursi36__Kalibrot/build*.log`. Demo logs: `demo_real.log`, `demo_sim.log` in the same directory.

## Limitations / notes

- Runs in Octave, not MATLAB. `quadprog` comes from octave-optim, which uses Octave's `__qp__` active-set solver, not MATLAB's
  interior-point solver. QP iteration counts therefore differ from the paper (paper: QP 12 and Pinv 6 iterations on the real KUKA;
  here qp reaches its best at iteration 3 and pinv at 20, with the fit on a 1/10 subsample).
- Symbolic kinematics (`getPose`/`getDerivs`) and all plotting (`VisualizeResults`, which needs Peter Corke's Robotics Toolbox) are not exercised.
- The train/test split in the paper is not specified; I use a random 80/20 split with seed 0. The paper's QP bounds for the
  real robot are not given; I use the bounds from `tests/Calibration_Kuka.m`.
- Upstream bug (not fixed, worked around with a MaxIter cap): the LM stop test `lambda >= 1e6` can never fire because lambda is clamped at 1e3.
- Octave is slow for this loop-heavy classdef code (about 4.5 ms per sample per iteration for 7 DOF), hence the 1/10 training subsample by default.
