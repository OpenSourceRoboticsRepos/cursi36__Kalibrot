# CLAUDE.md

## What this is

Kalibrot (Cursi, Bai, Kormushev, IROS 2021): a MATLAB package for robot kinematic calibration.
It identifies the DH parameters of a serial robot from joint values `Q` (nj x m) and measured
end-effector poses `P_m` (position + quaternion, any subset of the 7 components) by a damped
(Levenberg-Marquardt style) Gauss-Newton loop with analytic derivatives. Two step solvers:
`pinv` (pseudo-inverse) and `qp` (bounded quadratic program via `quadprog`). It also reports the
identification matrix K (which parameters are identifiable / only in linear combination) and
observability measures.

## Layout

- `Calibrate.m` - entry point: `[DH,P,W,Info] = Calibrate(Robot,dim,P_m,Q,DH0,W,w_p,Limits,options)`;
  `options.solver` = "pinv" | "qp", `options.damping`, `options.MaxIter`, `options.Visualize{1}`.
- `getModel.m` - the optimisation loop (LM damping, rank analysis / base parameters, quadprog call).
- `RobotKinematics.m` - classdef; `getPoseNum` (FK) and `getKineDeriv_Ana` (FK + analytic
  derivatives wrt DH) are what calibration uses. The constructor also builds a symbolic model
  (Symbolic Math Toolbox) used only by `getPose`/`getDerivs`.
- `AnalyzeData.m` (observability), `rsqrd.m` (R^2), `VisualizeResults.m` (plots; needs Peter
  Corke's Robotics Toolbox `SerialLink`), `Mycombvec.m`.
- `tests/Calibration_{3r,Stanford,Kuka}.m` - simulated examples with bundled `.mat` data
  (`getData_*.m` regenerate them). `RealRobotsData/KUKA_IIWA_LBR14/` - real Vicon dataset
  (63500 samples, `Q_KUKA.txt` 7 cols, `P_KUKA.txt` xyz in m) and the authors' calibrated
  `DH_params_{pinv,qp}.mat`. There is no script for the real data upstream.

## Build / run

Upstream: MATLAB with Optimization Toolbox (quadprog/optimoptions), Symbolic Math Toolbox
(constructor), Deep Learning Toolbox (`mse`), Robotics Toolbox (plots). Run e.g.
`cd tests; Calibration_Kuka`.

## Docker (replication, GNU Octave instead of MATLAB)

```
docker build --progress=plain -t osrr/cursi36__kalibrot:demo .
docker run --rm --name osrr_kalibrot osrr/cursi36__kalibrot:demo
```

- `Dockerfile` (ubuntu:24.04, Octave 8.4 + octave-optim 1.6.2 for `quadprog`) copies the repo to
  `/opt/kalibrot` and runs `docker/patch_octave.py` on that copy (string-class `"a"+num2str`
  and `== "pinv"` rewritten, symbolic model skipped unless `KALIBROT_SYMBOLIC=1`, test plotting
  off, `KALIBROT_MAXITER` override in tests). Shims in `docker/shims/`: `optimoptions`, `mse`, `sgtitle`.
- `docker/run_demo.sh`: simulated tests (`docker/run_sim_tests.m`) then the real KUKA
  calibration (`docker/run_kuka_real.m`, 80/20 random split, seed 0, fit on every 10th
  training point by default) compared with the paper's Table II; prints `[demo] RESULT: PASS|FAIL`.
- Env: `SKIP_SIM=1`, `SIM_TESTS="{'Calibration_Kuka'}"`, `KALIBROT_SUBSAMPLE=1` (all 50800 train
  points, ~4 min per iteration), `KALIBROT_MAXITER`, `KALIBROT_SEED`.
- Note: in `getModel.m` the stop test `lambda >= 1e6` can never fire since lambda is clamped at
  1e3, so converged runs keep iterating to MaxIter; the demo caps MaxIter and reports the
  iteration at which the best cost was reached.
- Octave is slow here (~4 ms per point per iteration for a 7-DOF arm), hence the caps.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/cursi36__kalibrot:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/cursi36__kalibrot:demo osrr/cursi36__kalibrot:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
