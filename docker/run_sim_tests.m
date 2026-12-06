% Runs the three bundled simulated calibration tests (3R, Stanford 6DOF, KUKA 7DOF) with
% both solvers and prints the DH-parameter errors w.r.t. the ground truth.
function ok = run_sim_tests(tests)
  if nargin < 1, tests = {'Calibration_3r', 'Calibration_Stanford', 'Calibration_Kuka'}; end
  root = getenv('KALIBROT_ROOT'); if isempty(root), root = '/opt/kalibrot'; end
  ok = true;
  for t = tests
    cd(fullfile(root, 'tests'));
    t0 = tic;
    [cmp, err, Ip, Iq] = feval(t{1});
    ep = max(abs(err(:,1))); eq = max(abs(err(:,2)));
    printf('[demo] %-22s pinv: conv@%d/%d it, mse=[%s] max|dDH|=%.3g ; qp: conv@%d/%d it, mse=[%s] max|dDH|=%.3g (%.0f s)\n', t{1}, ...
      conv_iter(Ip), Ip.iter, sprintf('%.2g ', Ip.mse), ep, conv_iter(Iq), Iq.iter, sprintf('%.2g ', Iq.mse), eq, toc(t0));
    printf('[demo]   DH real | pinv | qp :\n'); disp(cmp');
  end
end

function k = conv_iter(I)
  % first iteration at which the best cost reached its final value (to 1e-6 relative)
  e = I.err_iter; k = find(e <= e(end)*(1+1e-6), 1);
end
