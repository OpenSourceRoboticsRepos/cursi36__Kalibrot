% Kalibrot on the bundled real KUKA LBR iiwa 14 dataset (RealRobotsData/), reproducing
% Table II of the IROS 2021 paper (MSE in mm^2 on 80% train / 20% test split).
% Initial DH = KUKA LBR iiwa 7 nominal (Table IIIa, same as tests/Calibration_Kuka.m DH_real),
% bounds for QP = tests/Calibration_Kuka.m Limits.
% Env: KALIBROT_SUBSAMPLE (default 10 = fit on every 10th training point), KALIBROT_SEED (default 0),
%      KALIBROT_MAXITER (default 30). Evaluation always uses all train/test points.
function res = run_kuka_real()
  root = getenv('KALIBROT_ROOT'); if isempty(root), root = '/opt/kalibrot'; end
  addpath(root);
  d = fullfile(root, 'RealRobotsData', 'KUKA_IIWA_LBR14');
  Q_all = load(fullfile(d, 'Q_KUKA.txt'))';   % 7 x 63500
  P_all = load(fullfile(d, 'P_KUKA.txt'))';   % 3 x 63500 (m)
  M = columns(Q_all);
  seed = str2double(getenv('KALIBROT_SEED')); if isnan(seed), seed = 0; end
  sub = str2double(getenv('KALIBROT_SUBSAMPLE')); if isnan(sub), sub = 10; end
  maxit = str2double(getenv('KALIBROT_MAXITER')); if isnan(maxit), maxit = 30; end
  rand('twister', seed);
  perm = randperm(M);
  ntr = round(0.8*M);
  tr = sort(perm(1:ntr)); te = sort(perm(ntr+1:end));
  tr_fit = tr(1:sub:end);
  printf('[demo] KUKA real data: %d points, train %d (fit on %d), test %d\n', M, numel(tr), numel(tr_fit), numel(te));

  n_joints = 7;
  Robot = RobotKinematics(n_joints, 'rrrrrrr', eye(4), []);
  DH = [0.34 3.1415926 0 1.5707963
        0    3.1415926 0 1.5707963
        0.4  0         0 1.5707963
        0    3.1415926 0 1.5707963
        0.4  0         0 1.5707963
        0    3.1415926 0 1.5707963
        0.1257 0       0 0];
  Limits(1:7,1:4,1) = [0.2 pi-5*pi/180 0 -pi/2; 0 -pi 0 -pi/2; 0 0 0 -pi/2; 0 -pi 0 -pi/2; 0 0 0 -pi/2; 0 pi-5*pi/180 0 -pi/2; 0 0 0 0];
  Limits(1:7,1:4,2) = [0.4 pi 0.1 pi/2; 0.1 pi 0 pi/2; 0.5 0 0 pi/2; 0 pi 0.1 pi/2; 0.5 0 0 pi/2; 0 pi 0 pi/2; 0.3 0 0 0];
  w_p = ones(7,4);
  dim = [1 2 3];
  Q = Q_all(:, tr_fit); P_m = P_all(:, tr_fit);
  W = ones(3, columns(Q));

  x0 = reshape(DH', 28, 1);
  res.init_train = axis_mse(Robot, x0, Q_all(:,tr), P_all(:,tr));
  res.init_test  = axis_mse(Robot, x0, Q_all(:,te), P_all(:,te));
  printf('[demo] initial model MSE (mm^2)  train x/y/z = %.2f %.2f %.2f | test = %.2f %.2f %.2f\n', res.init_train, res.init_test);

  for s = {'pinv', 'qp'}
    options = struct();
    options.solver = s{1}; options.damping = 1e-2; options.MaxIter = maxit;
    options.Visualize = {false, zeros(7,1)};
    t0 = tic;
    [x, ~, ~, Info] = Calibrate(Robot, dim, P_m, Q, DH, W, w_p, Limits, options);
    el = toc(t0);
    mtr = axis_mse(Robot, x, Q_all(:,tr), P_all(:,tr));
    mte = axis_mse(Robot, x, Q_all(:,te), P_all(:,te));
    res.(s{1}) = struct('x', x, 'train', mtr, 'test', mte, 'iter', Info.iter, 'sec', el);
    ci = find(Info.err_iter <= Info.err_iter(end)*(1+1e-6), 1);
    printf('[demo] %-4s: converged at iter %d (ran %d), %.0f s; MSE (mm^2) train x/y/z = %.2f %.2f %.2f | test = %.2f %.2f %.2f\n', ...
           s{1}, ci, Info.iter, el, mtr, mte);
  end
  A = load(fullfile(d, 'DH_params_pinv.mat')); B = load(fullfile(d, 'DH_params_qp.mat'));
  ang = false(28,1); ang(2:4:end) = true; ang(4:4:end) = true;
  dd = @(a,b) max(abs(ifelse_ang(a-b, ang)));
  res.pinv_vs_authors = dd(res.pinv.x, A.DH_params_pinv);
  res.qp_vs_authors   = dd(res.qp.x,   B.DH_params_qp);
  res.authors_pinv_test = axis_mse(Robot, A.DH_params_pinv, Q_all(:,te), P_all(:,te));
  res.authors_qp_test   = axis_mse(Robot, B.DH_params_qp,   Q_all(:,te), P_all(:,te));
  printf('[demo] authors'' bundled DH_params_pinv.mat test MSE = %.2f %.2f %.2f ; DH_params_qp.mat = %.2f %.2f %.2f\n', res.authors_pinv_test, res.authors_qp_test);
  printf('[demo] max |DH ours - authors| (angles mod 2pi): pinv %.4g, qp %.4g\n', res.pinv_vs_authors, res.qp_vs_authors);
  printf('[demo] DH (d theta a alpha per joint)  ours-pinv | authors-pinv | ours-qp | authors-qp\n');
  disp([res.pinv.x A.DH_params_pinv res.qp.x B.DH_params_qp]);
  printf('[demo] paper Table II (mm^2): QP train 1.63 0.17 0.07 test 1.59 0.17 0.07 ; Pinv train 1.63 0.16 0.06 test 1.59 0.16 0.07 ; initial test 21.6 5.94 1469\n');
end

function e = ifelse_ang(e, ang)
  e(ang) = atan2(sin(e(ang)), cos(e(ang)));
end

function m = axis_mse(Robot, x, Q, P)
  n = columns(Q); E = zeros(3, n);
  for i = 1:n
    [~, ~, p] = Robot.getPoseNum(Q(:,i), x);
    E(:,i) = P(:,i) - p(1:3);
  end
  m = mean(E.^2, 2)' * 1e6;   % m^2 -> mm^2
end
