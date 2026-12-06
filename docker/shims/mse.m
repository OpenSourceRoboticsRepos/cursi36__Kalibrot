% Octave shim for Deep Learning Toolbox mse(): mean of squared elements
function y = mse(e)
  y = mean(e(:).^2);
end
