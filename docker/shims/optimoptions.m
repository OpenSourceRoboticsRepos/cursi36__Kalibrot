% Octave shim for Optimization Toolbox optimoptions(solver, name, value, ...)
% -> plain optimset struct understood by the optim package's quadprog
function o = optimoptions(solver, varargin)
  o = struct();
  for k = 1:2:numel(varargin)
    o.(varargin{k}) = varargin{k+1};
  end
  if isfield(o, 'display'), o.Display = o.display; o = rmfield(o, 'display'); end
end
