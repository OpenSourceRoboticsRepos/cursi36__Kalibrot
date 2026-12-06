#!/bin/bash
# Headless Kalibrot demo in GNU Octave:
#  1) bundled simulated calibration tests (default 3R + Stanford 6DOF; SIM_TESTS="{'Calibration_3r','Calibration_Stanford','Calibration_Kuka'}"
#     for all three), pinv + qp solvers, MaxIter capped at KALIBROT_MAXITER (default 30)
#  2) calibration of the real KUKA LBR iiwa 14 dataset (RealRobotsData, 63500 Vicon samples), 80/20 split,
#     compared with Table II of the paper. PASS if test MSE per axis <= 2x paper + 0.1 mm^2 for both solvers.
# Env: SKIP_SIM=1 skips step 1; KALIBROT_SUBSAMPLE=N fits on every N-th training point (default 10; 1 = all 50800).
set -o pipefail
cd /opt/kalibrot
export KALIBROT_MAXITER=${KALIBROT_MAXITER:-30}
DEFAULT_TESTS="{'Calibration_3r','Calibration_Stanford'}"
SIM_TESTS=${SIM_TESTS:-$DEFAULT_TESTS}
NOISE='^(\*\*\*\*\*SOLVE|iter =|lambda =|err|Initial err|\*\*\*\*\*\*\*\*\*CALIB|MAX ITER|ERROR NOT|PARAMETERS NOT|warning: function|warning: called|    [A-Za-z/]|$)'
rc=0
if [ -z "$SKIP_SIM" ]; then
  octave-cli --no-gui -q --eval "pkg load optim; addpath('/opt/kalibrot_shims'); run_sim_tests($SIM_TESTS);" 2>&1 \
    | grep -vE "$NOISE" || rc=1
fi
octave-cli --no-gui -q --eval "
pkg load optim; addpath('/opt/kalibrot_shims');
r = run_kuka_real();
paper = struct('pinv', [1.59 0.16 0.07], 'qp', [1.59 0.17 0.07]);
ok = all(r.pinv.test <= 2*paper.pinv + 0.1) && all(r.qp.test <= 2*paper.qp + 0.1);
if ok, disp('[demo] RESULT: PASS'); else, disp('[demo] RESULT: FAIL'); exit(2); end
" 2>&1 | grep -vE "$NOISE" || rc=1
[ $rc -eq 0 ] || echo "[demo] RESULT: FAIL (octave error, rc=$rc)"
exit $rc
