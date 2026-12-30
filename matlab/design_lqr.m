% design_lqr.m  Step 8: MATLAB LQR cross-check of the Python LQI design.
clear; clc;                  % empty the workspace and the Command Window
format long g                % print numbers with all their digits

% Work in this script's own folder (matlab/), whatever MATLAB's current folder is.
% mfilename('fullpath') = this file's path without '.m'; fileparts keeps the folder part.
here = fileparts(mfilename('fullpath'));
load(fullfile(here, 'lqr_problem.mat'));

% --- 1. gain ---
% gain, Riccati solution, closed-loop poles
[K, S, P] = lqr(A, B, Q, R);

% --- 2. compare with Python ---
dK = abs(K - K_python);
gap = max(dK(:));
relative = gap / max(abs(K_python(:)));
fprintf('max |dK| = %.3e\nrelative |dK| = %.3e\n', [gap relative]')

% --- 3. closed-loop poles and damping ---
re = real(P);
im = imag(P);
mag = abs(P);
zeta = -re ./ mag;
fprintf('    Real      Imag    Damping'); 
fprintf('\n'); 
fprintf('%9.3f %+9.3f %8.3f\n', [re im zeta]')

% --- 4. margins, one virtual channel broken at a time ---
names = {'T', 'tau_x', 'tau_y', 'tau_z'};
for ch = 1:4
    K_v = J * K;
    k_c = K_v(ch, :);

    B_v = B / J;
    b_c = B_v(:, ch);

    A_l = A - B_v * K_v + b_c * k_c;
    sys = ss(A_l, b_c, k_c, 0);
    mg = allmargin(sys);

    % print results
    fprintf('%s\n', names{ch})
    fprintf('Gain margins:'); fprintf(' %.3g', mg.GainMargin); fprintf('\n');
    fprintf('Gain margin frequencies [rad/s]:'); fprintf(' %.3g', mg.GMFrequency); fprintf('\n');
    fprintf('Phase margins [deg]:'); fprintf(' %.3g', mg.PhaseMargin); fprintf('\n');
    fprintf('Phase margin frequencies [rad/s]:'); fprintf(' %.3g', mg.PMFrequency); fprintf('\n');
    fprintf('Delay margins [ms]:'); fprintf(' %.3g', mg.DelayMargin * 1000); fprintf('\n');
    fprintf('Stable:'); fprintf(' %.3g', mg.Stable); fprintf('\n');
end

% --- 5. step on the linear closed loop ---
A_cl = A - B * K;

B_cl = zeros(19, 1);

C_cl = zeros(1, 19);
C_cl(1, 1) = 1.0;

closed_sys = ss(A_cl, B_cl, C_cl, 0.0);
x0 = zeros(19, 1);
x0(1, 1) = -1;

[y, t] = initial(closed_sys, x0);     % y: output at each time, t: the times
y_step = y + 1;
si = stepinfo(y_step, t, 1);
fprintf('Settling time [s]:'); fprintf(' %.3g', si.SettlingTime); fprintf('\n');
fprintf('Overshoot [%%]:'); fprintf(' %.3g', si.Overshoot); fprintf('\n');

figure; plot(t, y_step); grid on; xlabel('time [s]'); ylabel('x [m]');
title('Linear closed loop, x step 0 → 1 m (no error clip, no integral band)');
exportgraphics(gcf, fullfile(here, 'step_x.png'));   % gcf = "get current figure"

save(fullfile(here, 'lqr_gain.mat'), 'K', 'P', 'S');    % P - poles, S - riccati solution