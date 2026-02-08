%% 0.  Load / define your data  ------------------------------------------
%  Assume column vectors t (seconds) and y (your red signal) are in workspace.
%  If they are in a file, replace this section with a loader (csvread, readmatrix, etc.)
function [y_fit]=damped_sinusoid(t,y)
%% 1.  Damped‑sinusoid model --------------------------------------------
% p = [A  alpha  f0  phi  c]
modelFun = @(p, t) ...
    p(1) .* exp(-p(2).*t) .* sin(2*pi*p(3).*t + p(4)) + p(5);

%% 2.  Build *robust* initial guesses ------------------------------------
% --- Amplitude (A0) ------------------------------------------------------
A0 = max(abs(y));                        % crude but adequate

% --- Frequency (f0) ------------------------------------------------------
% Use FFT peak (excluding the DC component) for a good first guess
N   = numel(y);
Y   = fft(y - mean(y));
[~, idx] = max(abs(Y(2:floor(N/2))));    % ignore DC term
fs  = 1/mean(diff(t));                   % sample rate (Hz)
f0  = (idx) * fs / N;                    % fundamental freq in Hz

% --- Damping (alpha) -----------------------------------------------------
% Approximate logarithmic decrement between successive peaks
[pks, locs] = findpeaks(abs(y), 'MinPeakDistance', round(0.5*fs/f0));
if numel(pks) >= 2
    delta      = mean(diff(log(pks)));   % ln ratio of successive peaks
    alpha0     = -delta/mean(diff(t(locs))); % first‑order estimate
else
    alpha0     = 1;                      % fall‑back
end

% --- Phase (phi) and offset (c) -----------------------------------------
phi0 = 0;
c0   = mean(y);

p0   = [A0, alpha0, f0, phi0, c0];       % starting vector

%% 3.  Fit with lsqcurvefit ----------------------------------------------
% Bounds: keep them wide but physically sensible
lb = [0,   0,      0,   -2*pi, -Inf];
ub = [Inf, Inf,  Inf,    2*pi,  Inf];

opts = optimoptions('lsqcurvefit', ...
         'Display',        'iter', ...
         'FiniteDifferenceType','central', ...
         'MaxFunctionEvaluations', 2e3);

[p_opt,~,resid,~,~,~,J] = lsqcurvefit(modelFun, p0, t, y, lb, ub, opts);

% 95 % confidence intervals (optional)
ci = nlparci(p_opt, resid, 'jacobian', J);

%% 4.  Reconstruct and visualise -----------------------------------------
y_fit = modelFun(p_opt, t);

y_fit=y_fit-c0;

% figure
% plot(t, y,      'r', 'DisplayName','Measured (red)')
% hold on
% plot(t, y_fit,  'b', 'LineWidth',1.2, 'DisplayName','Fitted damped sine')
% xlabel('Time [s]'), ylabel('Amplitude')
% legend, grid on
% title('Damped‑sinusoid fit (no amplitude scaling)')

% %% 5.  Report parameters --------------------------------------------------
% fprintf('\n----- Fitted Parameters ---------------------------------\n');
% fprintf('A     = %.4g   (95%% CI: [%.4g, %.4g])\n', p_opt(1), ci(1,1), ci(1,2));
% fprintf('alpha = %.4g   (95%% CI: [%.4g, %.4g])\n', p_opt(2), ci(2,1), ci(2,2));
% fprintf('f0    = %.4g Hz (95%% CI: [%.4g, %.4g])\n', p_opt(3), ci(3,1), ci(3,2));
% fprintf('phi   = %.4g rad (95%% CI: [%.4g, %.4g])\n', p_opt(4), ci(4,1), ci(4,2));
% fprintf('c     = %.4g   (95%% CI: [%.4g, %.4g])\n', p_opt(5), ci(5,1), ci(5,2));
% fprintf('----------------------------------------------------------\n');
end
