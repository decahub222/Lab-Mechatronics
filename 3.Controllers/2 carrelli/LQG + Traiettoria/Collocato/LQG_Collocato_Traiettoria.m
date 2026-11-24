%% LQRKBF_Collocato_Traiettoria - LQR + Kalman filter + trajectory, COLLOCATED (target on x1)
% LAB Mechatronics - Linear Masses - 2 masses, 2 springs.
% Collocated version of LQRKBF_NonCollocato_Traiettoria_v2.m:
%   - LQR weights and Kalman tuning (dF = 0.01 N) taken from LQR_CollocatoKalman.m;
%   - the trajectory is imposed on x1 (the motor carriage), with the same segments as the
%     non-collocated case;
%   - x2 is NOT obtained by inversion: carriage 2 is driven by x1 through spring k2, so it is
%     simulated forward in time (stable dynamics):
%         m2*a2 + c2*v2 + k2*x2 + Fc2*sign(v2) = k2*x1
%     then u_ff comes from the equation of carriage 1 (it needs x1 only up to its 2nd derivative).
% Simulink models (unchanged): LQR_CollocatoTraiettoria_VM.slx, LQR_CollocatoTraiettoria_Real.slx
% They read: K_pp, K_i, A_kbf_d, B_kbf_d, Rif_Simulink.
clc; clear; close all;

Ts = 0.01;            % [s] sample time (same as Simulink)
cfg_name = 'C';       % configuration tag used by the comparison Live Script
xLimit   = 0.025;     % [m] max |position| allowed for the references (bench travel ~ +/-30 mm)

%% 1) Data (identified parameters)
R   = 0.698;    % [Ohm]  armature resistance
Kf  = 1.533;    % [N/A]  force constant
Kv  = 1.477;    % [Vs/m] back-EMF constant
Vdc = 24;       % [V]    DC bus

m1 = 0.709;  c1 = 1.697;  k1 = 306.4;     % carriage 1: [kg], [Ns/m], [N/m] (spring frame - m1)
m2 = 0.5445; c2 = 0.9604; k2 = 683.49;    % carriage 2: [kg], [Ns/m], [N/m] (spring m1 - m2)

cemf  = Kf*Kv/R;        % [Ns/m] back-EMF damping
c1_eq = c1 + cemf;      % [Ns/m] total damping on m1
Ku    = Vdc*Kf/R;       % [N]    force per unit command u (duty cycle -1..1)

Fc1 = 0.244;  Fc2 = 0.070;   % [N] Coulomb friction, carriage 1 and 2
Vb  = 0.1932;                % [V] voltage drop (dead zone)
res_enc = [1/221570, 1/221230];   % [m/count] encoder resolution (count2M1, count2M2)

%% 2) State-space model, x = [v1; v2; x1; x2]
A = [-c1_eq/m1, 0,      -(k1+k2)/m1,  k2/m1;
      0,       -c2/m2,   k2/m2,      -k2/m2;
      1,        0,       0,           0;
      0,        1,       0,           0];
B = [Ku/m1; 0; 0; 0];
C_pos = [0 0 1 0;
         0 0 0 1];
fprintf('Open-loop poles:\n'); disp(eig(A));

%% 3) LQR with integral action on x1 (collocated) - weights of LQR_CollocatoKalman.m
C_track = [0, 0, 1, 0];
A_aug = [A, zeros(4,1); -C_track, 0];
B_aug = [B; 0];
dV1Max = 0.8;  dV2Max = Inf;  dX1Max = 0.045;  dX2Max = 1.5;  dIntMax = 0.006;  dUMax = 0.25;
Q     = diag(1 ./ [dV1Max, dV2Max, dX1Max, dX2Max, dIntMax].^2);
R_lqr = 1/dUMax^2;
K_aug = lqrd(A_aug, B_aug, Q, R_lqr, Ts);
K_pp  = K_aug(1:4);
K_i   = -K_aug(5);
fprintf('\nK_pp = %s, K_i = %.4f\n', mat2str(K_pp, 4), K_i);

%% 4) Discrete Kalman filter (predictor form) - tuning of LQR_CollocatoKalman.m
sys_p_d = c2d(ss(A, B, C_pos, zeros(2,1)), Ts, 'zoh');
Ad = sys_p_d.A;  Bd = sys_p_d.B;
G  = [1/m1 0; 0 1/m2; 0 0; 0 0];                 % disturbance forces on m1 and m2
sys_w_d = c2d(ss(A, G, C_pos, zeros(2,2)), Ts, 'zoh');
Gd = sys_w_d.B;
dF = 0.01;                                        % [N] disturbance force std (tuning knob)
Qk = Gd*diag([dF^2, dF^2])*Gd';
Rk = diag(res_enc.^2/12);                         % encoder quantization
[~, ~, Ko_t] = dare(Ad', C_pos', Qk, Rk);
Ko = Ko_t';                                       % [4x2] predictor gain
A_kbf_d = Ad - Ko*C_pos;                          % Discrete State-Space block "KBF"
B_kbf_d = [Bd, Ko];                               % inputs [u; x1_meas; x2_meas]
C_kbf_d = eye(4);  D_kbf_d = zeros(4,3);
fprintf('Kalman poles |z| = %s\n', mat2str(abs(eig(A_kbf_d)).', 3));

%% 5) Stability margins (loop broken at the plant input), without and with one sample of delay
C_q = C_track*C_pos';                             % picks the tracked measurement from y
Ac  = [Ad - Ko*C_pos - Bd*K_pp, Bd*K_i; zeros(1,4), 1];
Bc  = [Ko; -Ts*C_q];
Cc  = [-K_pp, K_i];
sys_K = ss(Ac, Bc, Cc, zeros(1,2), Ts);
sys_P = ss(Ad, Bd, C_pos, zeros(2,1), Ts);
sys_L   = -sys_K*sys_P;                           % loop gain, negative-feedback convention
sys_L_d = sys_L*tf(1, [1 0], Ts);                 % same loop with one sample of delay
[Gm0, Pm0, ~, Wcp0] = margin(sys_L);
[Gm1, Pm1, ~, Wcp1] = margin(sys_L_d);
fprintf('\nMargins without delay:                    GM = %.1f dB, PM = %.1f deg at %.2f Hz\n', ...
        20*log10(Gm0), Pm0, Wcp0/2/pi);
fprintf('Margins with 1 sample delay (worst case):  GM = %.1f dB, PM = %.1f deg at %.2f Hz\n', ...
        20*log10(Gm1), Pm1, Wcp1/2/pi);
fprintf('(with several crossover frequencies margin() returns the smallest margins)\n');
fig = figure('Name', 'Nyquist - loop gain', 'Color', 'w');
nyquist(sys_L, sys_L_d);  grid on;  axis([-3 1 -3 3]);
legend('no delay', '1 sample delay');  title('Nyquist of the loop gain L(z)');

%% 6) Trajectory of x1 (target), same segments as the non-collocated case
% Columns: name | type ('hold','step','sine') | t0 [s] | T [s] | x_start [m] | x_end [m] |
%          amp [m] (sine) | f [Hz] (sine) | ramp [s] (sine envelope rise/fall time)
t_end = 23;    % [s] = StopTime of the Collocato Simulink models (same duration as the non-collocated case)
seg = {
%  name                type    t0    T      x_start  x_end    amp     f    ramp
  'rest'               'hold'  0     0.5    0        0        0       0    0
  'step 0 -> 15 mm'    'step'  0.5   0.2    0        0.015    0       0    0
  'hold 15 mm'         'hold'  0.7   2.3    0.015    0.015    0       0    0
  'sine 1 Hz, 8 mm'    'sine'  3     5      0.015    0.015    0.008   1    1
  'hold 15 mm (2)'     'hold'  8     1.5    0.015    0.015    0       0    0
  'sine 2 Hz, 4 mm'    'sine'  9.5   4      0.015    0.015    0.004   2    0.5
  'hold 15 mm (3)'     'hold'  13.5  1.5    0.015    0.015    0       0    0
  'step 15 -> -15 mm'  'step'  15    0.5    0.015   -0.015    0       0    0
  'hold -15 mm'        'hold'  15.5  2.5   -0.015   -0.015    0       0    0
  'step -15 -> 0 mm'   'step'  18    0.5   -0.015    0        0       0    0
  'final rest'         'hold'  18.5  4.5    0        0        0       0    0
};
t_traj = (0:Ts:t_end)';
N_k = numel(t_traj);
X1 = traj_profile(t_traj, seg);             % [x1 v1 a1 j1 s1], N x 5
x1_ref = X1(:,1);  v1_ref = X1(:,2);  a1_ref = X1(:,3);

%% 7) Carriage 2: forward simulation driven by x1 (RK4, step h = Ts/100)
nsub = 100;  h = Ts/nsub;
t_f  = (0:h:t_end)';
X1f  = traj_profile(t_f, seg);              % x1 and v1 on the fine grid (analytic)
x1f  = X1f(:,1);
f2   = @(x2, v2, x1) (k2*(x1 - x2) - c2*v2 - Fc2*tanh(v2/1e-3))/m2;   % acceleration of carriage 2
x2f = zeros(size(t_f));  v2f = zeros(size(t_f));  a2f = zeros(size(t_f));
for n = 1:numel(t_f) - 1
    xa = x2f(n);  va = v2f(n);
    x1a = x1f(n);  x1b = x1f(n+1);  x1m = (x1a + x1b)/2;   % x1 at the mid-step (linear interpolation)
    k1x = va;            k1v = f2(xa, va, x1a);
    k2x = va + h/2*k1v;  k2v = f2(xa + h/2*k1x, va + h/2*k1v, x1m);
    k3x = va + h/2*k2v;  k3v = f2(xa + h/2*k2x, va + h/2*k2v, x1m);
    k4x = va + h*k3v;    k4v = f2(xa + h*k3x,   va + h*k3v,   x1b);
    x2f(n+1) = xa + h/6*(k1x + 2*k2x + 2*k3x + k4x);
    v2f(n+1) = va + h/6*(k1v + 2*k2v + 2*k3v + k4v);
    a2f(n)   = k1v;
end
a2f(end) = f2(x2f(end), v2f(end), x1f(end));
x2_ref = x2f(1:nsub:end);  v2_ref = v2f(1:nsub:end);  a2_ref = a2f(1:nsub:end);

%% 8) Feedforward from the equation of carriage 1
% m1*a1 = Ku*u - c1_eq*v1 - (k1+k2)*x1 + k2*x2 - Fc1*sign(v1)
F_fric1 = Fc1*tanh(v1_ref/1e-3);
F_tot   = m1*a1_ref + c1_eq*v1_ref + (k1+k2)*x1_ref - k2*x2_ref + F_fric1;
u_base  = F_tot/Ku;
u_ff    = u_base + sign(u_base)*Vb/Vdc;      % dead-zone compensation
u_ff_unsat = u_ff;
u_ff    = min(max(u_ff, -0.5), 0.5);

%% 9) Checks on the trajectory
fprintf('\nTrajectory: x1 in [%.1f, %.1f] mm, x2_ref in [%.1f, %.1f] mm, max|v1| = %.0f mm/s\n', ...
        1e3*min(x1_ref), 1e3*max(x1_ref), 1e3*min(x2_ref), 1e3*max(x2_ref), 1e3*max(abs(v1_ref)));
fprintf('max|u_ff| = %.3f (saturation 0.5)\n', max(abs(u_ff_unsat)));
if max(abs([x1_ref; x2_ref])) > xLimit
    warning('The reference goes beyond %.0f mm: check the segments before using the bench!', xLimit*1e3);
end
if any(abs(u_ff_unsat) > 0.5)
    warning('u_ff saturates: the trajectory is too aggressive for the motor.');
end

% Separate figures (one plot per window)
figure('Name', 'Calculated trajectory - positions', 'Color', 'w');
plot(t_traj, x1_ref*1e3, 'LineWidth', 1.8); hold on; grid on;
plot(t_traj, x2_ref*1e3, '--', 'LineWidth', 1.4);
yline([-1 1]*xLimit*1e3, 'r:', 'HandleVisibility', 'off');
xlabel('t [s]'); ylabel('x [mm]'); legend('x_1 target', 'x_2 (forward simulation)', 'Location', 'best');
title('Calculated trajectory (collocated, target x_1)');

figure('Name', 'Calculated trajectory - feedforward', 'Color', 'w');
plot(t_traj, u_ff, 'k', 'LineWidth', 1.5); hold on; grid on;
yline([-0.5 0.5], 'r:');
xlabel('t [s]'); ylabel('u_{ff} [-]'); title('Feedforward command u_{ff} (motor voltage = 24 V \cdot u)');

%% 10) Data for Simulink and for the comparison Live Script
% Rif_Simulink columns: [v1_ref, v2_ref, x1_ref, x2_ref, u_ff] (same order as the non-collocated case)
Rif_Simulink = timeseries(single([v1_ref, v2_ref, x1_ref, x2_ref, u_ff]), t_traj);
Rif_Simulink.Name = 'Riferimenti_Traiettoria';

traj = struct('config', cfg_name, 'tracked', 1, 'Ts', Ts, 't', t_traj, ...
              'x1', x1_ref, 'v1', v1_ref, 'a1', a1_ref, 'x2', x2_ref, 'v2', v2_ref, 'a2', a2_ref, ...
              'u_ff', u_ff, 'seg', {seg}, ...
              'model_vm', 'LQR_CollocatoTraiettoria_VM', 'model_real', 'LQR_CollocatoTraiettoria_Real', ...
              'design_script', mfilename, 'margins', struct('GM0_dB', 20*log10(Gm0), 'PM0', Pm0, ...
              'GM1_dB', 20*log10(Gm1), 'PM1', Pm1));

% Gains in single precision for the Arduino build (as in the non-collocated script)
K_pp = single(K_pp);
K_i  = single(K_i);
fprintf('\nReady: run %s (virtual) or %s (bench), then Confronto_Traiettoria_C.mlx\n', ...
        traj.model_vm, traj.model_real);

%% Local functions
function X = traj_profile(t, seg)
% Position and its first 4 derivatives for a list of segments. X = [x, v, a, j, s] (N x 5).
X = zeros(numel(t), 5);
for i = 1:size(seg, 1)
    typ = seg{i,2};  t0 = seg{i,3};  T = seg{i,4};
    xs = seg{i,5};  xe = seg{i,6};  amp = seg{i,7};  f = seg{i,8};  tr = seg{i,9};
    if i < size(seg, 1), in = t >= t0 & t < t0 + T; else, in = t >= t0; end
    tau = t(in) - t0;
    switch typ
        case 'hold'
            X(in, 1) = xs;
        case 'step'
            P = poly9(tau/T);                                   % [p dp ddp dddp ddddp]
            X(in, :) = [xs + (xe - xs)*P(:,1), (xe - xs)*P(:,2:5)./(T.^(1:4))];
        case 'sine'
            if 2*tr > T, error('Segment "%s": the ramps are longer than the segment.', seg{i,1}); end
            E = envelope(tau, T, tr);                           % [e e' e'' e''' e'''']
            w = 2*pi*f;
            S = zeros(numel(tau), 5);                           % derivatives of sin(w*tau)
            for n = 0:4, S(:, n+1) = w^n*sin(w*tau + n*pi/2); end
            D = zeros(numel(tau), 5);                           % Leibniz rule for (e*s)^(n)
            for n = 0:4
                for k = 0:n
                    D(:, n+1) = D(:, n+1) + nchoosek(n, k)*E(:, k+1).*S(:, n-k+1);
                end
            end
            X(in, :) = amp*D;
            X(in, 1) = X(in, 1) + xs;
        otherwise
            error('Unknown segment type "%s".', typ);
    end
end
end

function P = poly9(s)
% 9th-order smooth step 0 -> 1 on s in [0, 1] and its first 4 derivatives with respect to s.
s = min(max(s(:), 0), 1);
P = [126*s.^5 - 420*s.^6 + 540*s.^7 - 315*s.^8 + 70*s.^9, ...
     630*s.^4 - 2520*s.^5 + 3780*s.^6 - 2520*s.^7 + 630*s.^8, ...
     2520*s.^3 - 12600*s.^4 + 22680*s.^5 - 17640*s.^6 + 5040*s.^7, ...
     7560*s.^2 - 50400*s.^3 + 113400*s.^4 - 105840*s.^5 + 35280*s.^6, ...
     15120*s - 151200*s.^2 + 453600*s.^3 - 529200*s.^4 + 211680*s.^5];
end

function E = envelope(tau, T, tr)
% Amplitude envelope 0 -> 1 (rise time tr), 1, 1 -> 0 (fall time tr), with derivatives up to the 4th.
E = zeros(numel(tau), 5);  E(:, 1) = 1;
up = tau < tr;  dn = tau > T - tr;
P = poly9(tau(up)/tr);       E(up, :) = P./(tr.^(0:4));
P = poly9((T - tau(dn))/tr); E(dn, :) = P.*((-1).^(0:4))./(tr.^(0:4));
end
