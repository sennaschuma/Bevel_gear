function [Hv1,Hv2,Hv3]=energy_dislocation_hardness(M)
% relation between specific cutting energy and dislocation density
% set parameter
% h=1.88e5;
alphas=2.5;
% c4=7;
b=2.48e-7;% Bunge vector
% epsilon=0.2;
% Gm=0.76;% j/m2
% thetam=15;% deg
u=80.7;% GPa, shear modulus
% theta0=2.5;% deg
n=2.35;
k=1;
% rg,r

M=3.0;

% stored energy, E, J/mm3, use a fix value
E=2026.8*0.06;

% material constant
C=0.2;

% the relationship between dislocation energy qst and surface hardness hv,
Hv1=sqrt(E*u*0.09*alphas^2*M^2/C);

% % relation function 2
% Hv2=(E/(c1*u*b*M)*d/(1/alphas+c2))^n*k;

% experimental measured stored energy
Hv3=((9e-5)^-1*E).^(1/2.352);


figure
plot(Hv1,E);
hold on
plot(Hv2,E);
legend('Estimated','Experiment')


% -------------------------------------------------------
% Example: Linear regression for an equation p = C * Hv
% -------------------------------------------------------

% 1) Example measured data (replace with your own!)
E_data = linspace(400,800,8);     % Hardness or velocity, etc.
HV_data  = ((9e-5)^-1*E_data).^(1/2.352); % Pressure or measured variable

% -------------------------------------------------------
% Approach A: Force the best-fit line through the origin
%   p = C * Hv, with no intercept
% -------------------------------------------------------
% The slope 'C' that minimizes sum of squared errors forcing zero intercept
C_forced = (Hv_data' * E_data) / (Hv_data' * Hv_data);

fprintf('--- Forced zero intercept ---\n');
fprintf('Slope C = %g\n', C_forced);

% Predicted p values from forced fit
p_fit_forced = C_forced .* Hv_data;

% -------------------------------------------------------
% Approach B: Standard linear fit with slope & intercept
% -------------------------------------------------------
% polyfit(x, y, n) finds the best-fit polynomial of degree n
coeffs = polyfit(Hv_data, p_data, 1); 
% coeffs(1) = slope, coeffs(2) = intercept
slope     = coeffs(1);
intercept = coeffs(2);

fprintf('\n--- Linear fit (polyfit) ---\n');
fprintf('Slope     = %g\n', slope);
fprintf('Intercept = %g\n', intercept);

% Evaluate the fit across the original x-values
p_fit_poly = polyval(coeffs, Hv_data);

% -------------------------------------------------------
% Plot the data and the fits
% -------------------------------------------------------
figure('Name','Linear Regression','Color','w');
hold on;
% Plot raw data
plot(Hv_data, p_data, 'o', 'MarkerSize', 8, 'LineWidth', 1.5, ...
     'DisplayName','Measured Data');
% Plot forced-zero-intercept fit
plot(Hv_data, p_fit_forced, '--', 'LineWidth', 1.5, ...
     'DisplayName','Forced Zero-Intercept Fit');
% Plot general linear fit
plot(Hv_data, p_fit_poly, '-', 'LineWidth', 1.5, ...
     'DisplayName','Standard Linear Fit');
hold off;
grid on;
xlabel('H_v');
ylabel('p');
title('Linear Regression: p vs. H_v');
legend('Location','best');


% % Wg,dislocation generation,annihilation
% 
% drp=h*sqrt(r)*epsilon;
% drm=r*epsilon;
% 
% Ed=alphas*u*b^2;
% 
% Wg=Ed*(drp-drm);
% 
% % Wm, dislocation movement
% Wm=tau*epsilon;
% 
% % Wcd, continusou dynamic recrystallization
% ds=c4/r^0.5;
% theta=theta0+b*rg^0.5;
% dG=Gm*epsilon/(2*3^0.5*ds*thetam*rg^0.5)*log(thetam/theta);
% 
% Wcd=3*dG/ds;

end