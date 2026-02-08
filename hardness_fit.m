%% -------------------------------------------------------------
%  Weighted least-squares for H_v  vs.  x = α_i M μ b √ρ
%  Replace x, Hv, sigmaHv with your own data
% ---------------------------------------------------------------
x        = [1.01e3 1.05e3 1.16e3 1.17e3]';   % predictor
Hv       = [535    495    655    640   ]';   % response
sigmaHv  = [ 25     30     35     35   ]';   % 1σ error bars in H_v

%% (1)  Build a table with inverse-variance weights
w = 1 ./ sigmaHv.^2;                % weights = 1/var
tbl = table(x, Hv, w, 'VariableNames',{'x','Hv','w'});

%% (2)  Fit H_v = a + K_v * x using the supplied weights
mdl = fitlm(tbl, 'Hv ~ x', 'Weights', tbl.w);   % linear model

% If theory demands intercept = 0, uncomment the next line instead:
% mdl = fitlm(tbl, 'Hv ~ 0 + x', 'Weights', tbl.w);

%% (3)  Extract coefficients and their 95 % CIs
coef   = mdl.Coefficients.Estimate;           % [a ; K_v]
CI     = coefCI(mdl);                         % 95 % CI
a      = coef(1);  a_CI  = CI(1,:);
Kv     = coef(end); Kv_CI = CI(end,:);

fprintf('Intercept a  = %.3f  (95%% CI %.3f–%.3f)\n', a,  a_CI );
fprintf('Slope    K_v = %.3f  (95%% CI %.3f–%.3f)\n', Kv, Kv_CI);

%% (4)  Generate fitted line + 95 % confidence band for plotting
xfit   = linspace(min(x)*0.97, max(x)*1.03, 200)';
% [ yfit, yCI ] = predict(mdl, xfit, 'PredOpt','curve');
xfit_tbl = table(xfit, 'VariableNames', {'x'});
[ yfit, yCI ] = predict(mdl, xfit_tbl);

%% (5)  Plot
figure;  hold on;  box on
% Data with error bars
errorbar(x, Hv, sigmaHv, 'b.', 'MarkerSize',18, 'LineWidth',1.2)
% Confidence band
fill([xfit; flipud(xfit)], [yCI(:,1); flipud(yCI(:,2))], ...
     [0.85 0.85 0.95], 'EdgeColor','none', 'FaceAlpha',0.4)
% Fitted line
plot(xfit, yfit, 'r-', 'LineWidth',1.8)

xlabel('\alpha_i M \mu b \surd\rho')
ylabel('H_v  (Vickers)')
legend({'Experiment data', '95% confidence band', ...
        sprintf('WLS fit: K_v = %.3f', Kv)}, ...
        'Location','northwest')
pbaspect([1.5 1 1])     % square aspect so slope is visually honest
% axis tight
xlim([0 1200])
ylim([0 900])
grid on

%% (6)  Inspect point-wise ratios  H_v / x
Kv_i = Hv ./ x;
ratio_tbl = table(x, Hv, Kv_i, sigmaHv, ...
                  'VariableNames',{'x','Hv','Kv_i','σ_Hv'});
disp('Point-wise H_v / x ratios:');  disp(ratio_tbl);
