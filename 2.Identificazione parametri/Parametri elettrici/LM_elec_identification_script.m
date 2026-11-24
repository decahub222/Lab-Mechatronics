%% Linear Masses - Identification of the electrical (actuator) parameters
% LAB Mechatronics, Project 1 (Linear Masses / spring-mass chain). Identification of the
% actuator chain PoliArd driver -> DC motor -> rack and pinion -> carriage 1, i.e. of the law
% that turns the command $u$ of quick_start_linear_masses_poliard_v2.slx into a force on
% carriage 1. The mechanical parameters of carriage 1 and of the springs come from
% LM_mech_identification (file LM_mech_params.mat).

%% 1. Model
% Driver. The PoliArd board drives the motor with a PWM (490 Hz) on a DC bus $V_{dc}$. The
% command $u$ is the signed duty cycle, saturated to $\pm 0.5$ in the quick-start model, so
% the average armature voltage is
%
% $$V = V_{dc}\,u,\qquad |u|\le 0.5$$
%
% Motor (brushed DC) and rack and pinion (pitch radius $r_p$, $\omega = \dot{x}_1/r_p$):
%
% $$V = R\,i + L\frac{di}{dt} + K_e\,\omega + V_b\,\mathrm{sign}(i),\qquad F_m = \frac{K_t}{r_p}\,i$$
%
% $V_b$ is the brush/driver voltage drop. The electrical time constant $L/R$ (about 1.5 ms
% from the datasheet) is much shorter than the sampling time of the board ($T_s$ = 10 ms), so
% $L$ is neglected and cannot be identified with this acquisition. With the linear constants
% $K_f = K_t/r_p$ [N/A] (force constant) and $K_v = K_e/r_p$ [V s/m] (back-EMF constant):
%
% $$V = R\,i + K_v\,\dot{x}_1 + V_b\,\mathrm{sign}(i),\qquad F_m = K_f\,i$$
%
% In SI units $K_t = K_e$, hence $K_f = K_v$: the two constants are identified with two
% independent tests and their agreement is a check of the whole procedure. Carriage 1 with
% one spring $k$ to a fixed point:
%
% $$m_1\ddot{x}_1 + c_1\dot{x}_1 + F_c\,\mathrm{sign}(\dot{x}_1) + k\,(x_1 - x_0) = K_f\,i$$
%
% Eliminating the current (and neglecting $V_b$):
%
% $$m_1\ddot{x}_1 + \Big(c_1 + \frac{K_f K_v}{R}\Big)\dot{x}_1 + k\,x_1 = \frac{K_f}{R}\,V
% \quad\Rightarrow\quad \frac{X_1(s)}{V(s)} = \frac{K_f/R}{m_1 s^2 + (c_1 + c_{emf})\,s + k}$$
%
% with $c_{emf} = K_f K_v / R$, the damping added by the back-EMF when the motor is driven.
% Unknowns: $R$, $V_b$, $K_f$, $K_v$ and the offset $i_0$ of the current sensor.
%
% Tests (see the procedure LM_procedura_identificazione_elettrica.pdf):
%
% * T0 - offset: motor disabled, current recorded for a few seconds -> $i_0$.
% * T1 - staircase at standstill: slow staircase of $u$; at every step the carriage stops, so
% $\dot{x}_1 = 0$ and $V = R\,i + V_b\,\mathrm{sign}(i)$ gives $R, V_b$, while the static
% balance $k\,x_1 = K_f\,i + F_0 - F_c\,s$ ($s$ = direction of the last motion) gives $K_f$.
% * T2 - sine tests: $u = A\sin(2\pi f t)$ at several frequencies around the natural
% frequency. The steady-state phasors $V, I, X$ at the excitation frequency give
% $V = R\,I + K_v\,j\omega X$ (electrical equation, $R$ and $K_v$) and
% $k X = K_f I + \omega^2 m_1 X - j\omega c_1 X$ (mechanical equation, $K_f$, $m_1$, $c_1$).
% No numerical derivative of the encoder signal is needed.

%% 2. Settings
% Set useSyntheticData = true to run the whole pipeline on simulated tests (to check the code
% before the lab session). Set it to false to process the real recordings.
clear; close all; clc

useSyntheticData = true;    % true: simulated tests (code check) | false: real recordings

Vdc  = 24;                  % [V] DC bus selected in the Simulink model (M1 24 V output = 1)
uSat = 0.5;                 % saturation of u in the quick-start model
Ts   = 0.01;                % [s] sampling time of the model

% Spring stiffnesses measured statically [N/m] (same values as LM_mech_identification)
kSpring = containers.Map({'S1','S2','S3'}, {285.70, 557.09, 209.86});

% Names of the logged variables inside each .mat file (see the procedure, "Simulink model")
sig.x = 'simout';           % x1 [counts] (To Workspace already present in the model)
sig.i = 'i_log';            % current [A]  (To Workspace to be added on "Current [A]")
sig.u = 'u_log';            % command u [-] (To Workspace to be added on the u input)

% Datasheet values (Crouzet 82 890 0, 24 V version) and nominal pinion radius, used only
% for the comparison and for the suggested test amplitudes, never in the identification
ds.R  = 0.7;                % [ohm]
ds.Kt = 0.059;              % [N m/A] (= Ke in V s/rad)
ds.L  = 1.05e-3;            % [H]
rp_nom = 0.0762/2;          % [m] motor pinion pitch radius, ECP manual (7.62 cm pitch dia.)
                            %     - to be checked on the bench (motor has been replaced)

% Analysis options
opt.iMin   = 0.10;          % [A]   current below which sign(i) is not reliable (staircase)
opt.dxMove = 0.05e-3;       % [m]   minimum displacement between steps to count as "moved"
opt.tWin   = 15;            % [s]   sine tests: analysis window at the end of the record
opt.vSmooth = 1e-3;         % [m/s] smoothing velocity of sign() in the simulations

% Folder of this script: recordings are read from, and results saved to, this folder
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir) || ~isempty(strfind(mfilename, 'LiveEditorEvaluationHelper'))
    try
        scriptDir = fileparts(matlab.desktop.editor.getActiveFilename);
    catch
        scriptDir = pwd;
    end
end
dataFolder = fullfile(scriptDir, 'data_electrical');   % one .mat file per test
fprintf('Script folder: %s\n', scriptDir);

%% 3. Mechanical parameters of carriage 1 (from LM_mech_identification)
% $m_1$, $c_1$ and $F_c$ are needed for the suggested amplitudes, for the comparison with the
% sine tests and for the validation. The encoder calibration (counts/m) is taken from the
% same file.
mech = struct('m1', NaN, 'c1', NaN, 'Fc1', NaN, 'cpm', 1604.1*100, 'synthetic', true);
mechFile = fullfile(scriptDir, 'LM_mech_params.mat');
if exist(mechFile, 'file')
    S = load(mechFile);  M = S.LM_ID;
    mech.m1  = M.m_use(1);   mech.c1 = M.c_carriage(1);   mech.Fc1 = M.Fc_carriage(1);
    mech.cpm = M.cpm(1);     mech.synthetic = M.synthetic;
    fprintf('Mechanical parameters: m1 = %.3f kg, c1 = %.3f N s/m, Fc1 = %.3f N, %.1f counts/m\n', ...
            mech.m1, mech.c1, mech.Fc1, mech.cpm);
    if mech.synthetic
        warning(['LM_mech_params.mat was produced with SYNTHETIC data: run LM_mech_identification ' ...
                 'with useSyntheticData = false before using these values.']);
    end
else
    warning('LM_mech_params.mat not found: nominal encoder gain, no mechanical parameters.');
end

%% 4. Input profiles for the lab session
% Staircase (test T1). Levels of $u$ for a "Repeating Sequence Stair" block (Vector of output
% values = uStair, Sample time = tHold) connected to the u input in place of the Sine Wave.
% The first two levels are zero: enable the motor during that time. Before the full
% staircase run a short one up to about 0.04 and check current and displacement: stop the
% test if $|i|$ > iMax or $|x_1|$ > xMax. The levels are chosen with the datasheet values.
iMax  = 4;      % [A]  keep below the +-5 A range of the current sensor
xMax  = 15e-3;  % [m]  keep away from the travel stops (+-3 cm)
tHold = 3;      % [s]  hold time of each level (the carriage must stop)
du    = 0.01;   % step of u
springTest = 'S2';                                 % spring used in T1/T2 (stiffest kit)
kT   = kSpring(springTest);
Kf_g = ds.Kt/rp_nom;                               % guess of Kf [N/A]
uTop = min([iMax*ds.R, xMax*kT/Kf_g*ds.R]) / Vdc;  % highest level, from datasheet
uTop = du*floor(uTop/du);
uStair = [0 0 du:du:uTop, uTop-du:-du:-uTop, -uTop+du:du:0];
fprintf('\nT1 staircase with spring %s: %d levels, max |u| = %.2f, duration %.0f s\n', ...
        springTest, numel(uStair), uTop, numel(uStair)*tHold);
fprintf('  uStair = %s\n', mat2str(uStair, 3));

% Sine tests (test T2), preliminary amplitudes. Suggested amplitude of $u$ for each
% frequency so that $|x_1| \approx$ xSine and $|i|$ < iMax, from the datasheet and the
% mechanical parameters. The brush drop $V_b$ is not known yet: the final amplitudes are
% printed in Section 8b after the staircase test. Add frequencies near the natural frequency
% of carriage 1 (at resonance the amplitude of $u$ is small and friction matters most).
fSine = [0.5 1 1.5 2 2.5 3 3.5 4 5 6 8];           % [Hz]
xSine = 10e-3;                                     % [m] target amplitude of x1
m1g = mech.m1;  c1g = mech.c1;
if isnan(m1g), m1g = 2.4; c1g = 1; end             % rough guess when no mechanical data
pg = struct('R', ds.R, 'Kf', Kf_g, 'Kv', Kf_g, 'Vb', 0, 'm', m1g, 'c', c1g, 'k', kT, 'Vdc', Vdc);
fprintf('\nT2 sine tests with spring %s, preliminary (datasheet)\n', springTest);
uSine = suggestSineAmp(fSine, pg, xSine, iMax, uSat);

%% 5. Test log
% One row per recording: file name, type ('offset', 'stair' or 'sine'), frequency of the
% sine [Hz] (NaN for the others) and spring label.
testLog = {
%   file                        type       f [Hz]   spring
    'E0_offset_r1.mat',         'offset',  NaN,     ''
    'E1_stair_S2_r1.mat',       'stair',   NaN,     'S2'
    'E2_sine_S2_f0p5_r1.mat',   'sine',    0.5,     'S2'
    'E2_sine_S2_f1p0_r1.mat',   'sine',    1.0,     'S2'
    % ... add all the recordings here
    };

%% 6. Synthetic data (only for code check)
% ARBITRARY values, used only to generate fake recordings with the same sampling time,
% encoder and current-sensor quantisation of the real bench. They are not estimates of the
% real parameters. This section does nothing when useSyntheticData = false.
if useSyntheticData
    rng(2);
    truth = struct('R', 0.85, 'Vb', 0.30, 'Kf', 1.50, 'Kv', 1.50, 'm', 2.40, 'c', 1.5, ...
                   'Fc', 0.40, 'k', kT, 'x0', 0.4e-3, 'Vdc', Vdc, 'uSat', uSat, 'v0', opt.vSmooth);
    mech.m1 = truth.m;  mech.c1 = truth.c;  mech.Fc1 = truth.Fc;   % consistent with truth
    noise = struct('i0', 0.04, 'iStd', 0.05, 'iRes', 3.3/4095*10/(3.273-1.505), 'cpm', mech.cpm);
    testLog = {'E0_offset_r1.mat', 'offset', NaN, ''; 'E1_stair_S2_r1.mat', 'stair', NaN, springTest};
    for q = 1:numel(fSine)
        testLog(end+1,:) = {sprintf('E2_sine_%s_f%s_r1.mat', springTest, ...
                            strrep(sprintf('%.1f', fSine(q)), '.', 'p')), 'sine', fSine(q), springTest};
    end
    uSine = suggestSineAmp(fSine, truth, xSine, iMax, uSat, false);   % as after T1 (Sec. 8b)
    synth = cell(size(testLog,1), 1);
    for n = 1:size(testLog,1)
        switch testLog{n,2}
            case 'offset'
                uSeq = zeros(round(5/Ts), 1);  en = zeros(size(uSeq));
            case 'stair'
                uSeq = kron(uStair(:), ones(round(tHold/Ts), 1));
                en = ones(size(uSeq));  en(1:round(2/Ts)) = 0;            % enabled after 2 s
            case 'sine'
                tt = (0:round(30/Ts)-1)'*Ts;
                uSeq = uSine(fSine == testLog{n,3}) * sin(2*pi*testLog{n,3}*tt);
                en = double(tt >= 2);                                     % enabled after 2 s
        end
        synth{n} = simulateActuator(truth, uSeq, en, Ts, noise);
    end
end

%% 7. Load the recordings, current offset (T0)
% Every signal is resampled on the time vector of $x_1$. The command is saturated as in the
% model and converted to volts. The offset $i_0$ is the mean current of the T0 tests (motor
% disabled) and is removed from all the other tests.
nTests = size(testLog, 1);
D = repmat(struct('t',[],'u',[],'V',[],'i',[],'x',[]), nTests, 1);
for n = 1:nTests
    if useSyntheticData
        d = synth{n};
    else
        d = loadElecTest(fullfile(dataFolder, testLog{n,1}), sig);
    end
    D(n).t = d.t;  D(n).u = max(min(d.u, uSat), -uSat);  D(n).V = Vdc*D(n).u;
    D(n).i = d.i;  D(n).x = d.x / mech.cpm;
end
tType = testLog(:,2);

isOff = strcmp(tType, 'offset');
if any(isOff)
    iAll = vertcat(D(isOff).i);
    i0 = mean(iAll);
    fprintf('\nCurrent offset i0 = %.4f A, noise std = %.4f A (%d samples)\n', i0, std(iAll), numel(iAll));
else
    i0 = 0;
    warning('No offset test: current offset assumed zero.');
end
for n = 1:nTests, D(n).i = D(n).i - i0; end

%% 8. Staircase at standstill (T1): R, Vb and Kf
% For each level of $u$ the last 40 % of the hold time is averaged (the carriage must be at
% rest: levels where $x_1$ still moves are discarded). Two linear regressions:
%
% $$V_h = R\,i_h + V_b\,\mathrm{sign}(i_h),\qquad k\,x_h = K_f\,i_h + F_0 - F_c\,s_h$$
%
% $s_h = \pm 1$ is the direction of the last motion: at rest after a motion the friction
% force is (about) $F_c$ against it, so the static curve has a hysteresis of width
% $2F_c/K_f$ in current. Levels at which the carriage did not move (motor force below the
% static friction) are not used for $K_f$. Levels with $|i| <$ opt.iMin are not used for $R$.
st = struct('V',[],'i',[],'x',[],'s',[],'moved',[],'k',[]);
for n = find(strcmp(tType, 'stair'))'
    u = D(n).u;  ch = [1; find(abs(diff(u)) > 1e-9) + 1; numel(u) + 1];
    sPrev = 0;  xPrev = NaN;
    for h = 1:numel(ch) - 1
        idx = ch(h):ch(h+1) - 1;
        if numel(idx) < 20, continue; end
        w = idx(round(0.6*numel(idx)):end);                   % last 40 % of the level
        xm = mean(D(n).x(w));
        if max(D(n).x(w)) - min(D(n).x(w)) > 0.2e-3, continue; end   % still moving
        dx = xm - xPrev;
        moved = ~isnan(dx) && abs(dx) > opt.dxMove;
        if moved, sPrev = sign(dx); end
        st.V(end+1,1) = mean(D(n).V(w));  st.i(end+1,1) = mean(D(n).i(w));
        st.x(end+1,1) = xm;  st.s(end+1,1) = sPrev;  st.moved(end+1,1) = moved;
        st.k(end+1,1) = kSpring(testLog{n,4});
        xPrev = xm;
    end
end

R_st = NaN; Vb_st = NaN; Kf_st = NaN; F0_st = NaN; Fc_st = NaN;
R_st_std = NaN; Vb_st_std = NaN; Kf_st_std = NaN;
if ~isempty(st.V)
    % electrical regression
    se = abs(st.i) > opt.iMin;
    [th, sd] = lsqStd([st.i(se), sign(st.i(se))], st.V(se));
    R_st = th(1);  Vb_st = th(2);  R_st_std = sd(1);  Vb_st_std = sd(2);
    % force regression (only levels reached by a motion)
    sm = st.moved & st.s ~= 0;
    A  = [st.i(sm), ones(nnz(sm),1), -st.s(sm)];
    if numel(unique(st.s(sm))) < 2, A = A(:,1:2); end      % one direction only: no Fc
    [th, sd] = lsqStd(A, st.k(sm).*st.x(sm));
    Kf_st = th(1);  F0_st = th(2);  Kf_st_std = sd(1);
    if numel(th) > 2, Fc_st = th(3); end
    fprintf('\nStaircase (%d levels, %d for R, %d for Kf)\n', numel(st.V), nnz(se), nnz(sm));
    fprintf('  R  = %.3f +- %.3f ohm     (datasheet %.2f)\n', R_st, R_st_std, ds.R);
    fprintf('  Vb = %.3f +- %.3f V\n', Vb_st, Vb_st_std);
    fprintf('  Kf = %.3f +- %.3f N/A     (datasheet Kt/rp = %.3f)\n', Kf_st, Kf_st_std, ds.Kt/rp_nom);
    fprintf('  F0 = %.3f N (x0 = %.2f mm),  Fc = %.3f N\n', F0_st, F0_st/kT*1e3, Fc_st);
    if R_st < 0 || Kf_st < 0
        warning(['Negative R or Kf: the sign conventions of u, current and encoder do not ' ...
                 'agree. Check them (see the procedure) before using the results.']);
    end

    figure('Name','Staircase');
    subplot(1,2,1); hold on; grid on;
    plot(st.i, st.V, 'ko', 'LineWidth', 1);
    ip = linspace(min(st.i), max(st.i), 200);
    plot(ip, R_st*ip + Vb_st*sign(ip), 'r-', 'LineWidth', 1);
    xlabel('i [A]'); ylabel('V = V_{dc} u [V]'); title(sprintf('R = %.3f \\Omega, V_b = %.2f V', R_st, Vb_st));
    subplot(1,2,2); hold on; grid on;
    plot(st.i(sm & st.s > 0), st.k(sm & st.s > 0).*st.x(sm & st.s > 0), 'b^', ...
         st.i(sm & st.s < 0), st.k(sm & st.s < 0).*st.x(sm & st.s < 0), 'rv', ...
         st.i(~sm), st.k(~sm).*st.x(~sm), 'kx', 'LineWidth', 1);
    Fcp = Fc_st;  if isnan(Fcp), Fcp = 0; end
    plot(ip, Kf_st*ip + F0_st - Fcp, 'b-', ip, Kf_st*ip + F0_st + Fcp, 'r-');
    xlabel('i [A]'); ylabel('k x_1 [N]'); title(sprintf('K_f = %.3f N/A', Kf_st));
    legend('reached moving +', 'reached moving -', 'not moved', 'Location', 'northwest');
end

%% 8b. Amplitudes for the sine tests
% Same as Section 4, now with $R$, $V_b$ and $K_f$ identified from the staircase ($K_v = K_f$
% assumed). The dead band $V_b$ is compensated by adding $4V_b/\pi$ to the amplitude. Use
% these values for the T2 tests; if $|x_1|$ is much smaller or larger than xSine, scale $u$.
if ~isnan(R_st)
    pg = struct('R', R_st, 'Kf', Kf_st, 'Kv', Kf_st, 'Vb', max(Vb_st, 0), 'm', m1g, ...
                'c', c1g, 'k', kT, 'Vdc', Vdc);
    fprintf('\nT2 sine tests with spring %s, amplitudes from the staircase results\n', springTest);
    suggestSineAmp(fSine, pg, xSine, iMax, uSat);
end

%% 9. Sine tests (T2): R, Kv, Kf, m1, c1
% Phasors at the excitation frequency by a least-squares fit of
% $y(t) \approx a_0 + a\cos\omega t + b\sin\omega t$ ($Y = a - jb$) on an integer number of
% periods in the last opt.tWin seconds (steady state). Real least squares on real and
% imaginary parts of all the tests:
%
% $$V = R\,I + K_v\,j\omega X,\qquad k\,X = K_f\,I + \omega^2 m_1 X - j\omega c_1 X$$
%
% $c_1$ here also contains the Coulomb friction linearised at the test amplitude
% ($4F_c/(\pi\omega|X|)$), so it is larger than the viscous $c_1$ of the free decays. The
% ratio THD (residual of the fit / signal) flags distorted tests (friction, saturation).
%
% Brush drop. The drop $V_b\,\mathrm{sign}(i)$ is not sinusoidal and would bias $R$. It is
% removed in the time domain before computing the phasor of $V$: $V_d = V_b\,\mathrm{sign}(i)$
% where $|i| >$ opt.iMin, and $V_d = V - K_v\dot{x}_1$ (clipped to $\pm V_b$) in the dead band
% where the current is zero. $\dot{x}_1$ is the numerical derivative of the encoder signal,
% used only for this small correction; three iterations on $K_v$ are enough. Tests with
% $|X| <$ 1 mm or THD > 0.2 are listed but not used in the global fit.
sn = find(strcmp(tType, 'sine'))';
Vb_c = Vb_st;  if isnan(Vb_c), Vb_c = 0; end
R_dy = NaN; Kv_dy = NaN; Kf_dy = NaN; m1_dy = NaN; c1_dy = NaN;
Kv_dy_std = NaN; Kf_dy_std = NaN;
ph = struct('f',[],'V',[],'I',[],'X',[],'k',[],'thd',[],'use',[]);
KvIt = pickVal(Kf_st, 1.5);
for it = 1:3
    ph = struct('f',[],'V',[],'I',[],'X',[],'k',[],'thd',[],'use',[]);
    for n = sn
        f = testLog{n,3};  w = 2*pi*f;  t = D(n).t;
        Tp = 1/f;  nPer = floor(min(opt.tWin, t(end) - t(1))/Tp);
        sel = t > t(end) - nPer*Tp;
        v  = gradient(D(n).x, Ts);
        Vd = max(min(D(n).V - KvIt*v, Vb_c), -Vb_c);          % dead band: i = 0
        on = abs(D(n).i) > opt.iMin;
        Vd(on) = Vb_c*sign(D(n).i(on));
        [V, ~]  = phasor(t(sel), D(n).V(sel) - Vd(sel), w);
        [I, ~]  = phasor(t(sel), D(n).i(sel), w);
        [X, rx] = phasor(t(sel), D(n).x(sel), w);
        ph.f(end+1,1) = f;  ph.V(end+1,1) = V;  ph.I(end+1,1) = I;  ph.X(end+1,1) = X;
        ph.k(end+1,1) = kSpring(testLog{n,4});  ph.thd(end+1,1) = rx;
        ph.use(end+1,1) = abs(X) > 1e-3 && rx < 0.2;
    end
    u_ = logical(ph.use);
    if nnz(u_) < 2, break; end
    wv = 2*pi*ph.f(u_);  jwX = 1j*wv.*ph.X(u_);  Iu = ph.I(u_);  Xu = ph.X(u_);
    [th, sd] = lsqStd([real(Iu) real(jwX); imag(Iu) imag(jwX)], [real(ph.V(u_)); imag(ph.V(u_))]);
    R_dy = th(1);  Kv_dy = th(2);  Kv_dy_std = sd(2);  KvIt = Kv_dy;
end

if nnz(ph.use) >= 2
    u_ = logical(ph.use);  wv = 2*pi*ph.f(u_);  Iu = ph.I(u_);  Xu = ph.X(u_);
    Ae = [real(Iu), wv.^2.*real(Xu),  wv.*imag(Xu);
          imag(Iu), wv.^2.*imag(Xu), -wv.*real(Xu)];
    [th, sd] = lsqStd(Ae, [real(ph.k(u_).*Xu); imag(ph.k(u_).*Xu)]);
    Kf_dy = th(1);  m1_dy = th(2);  c1_dy = th(3);  Kf_dy_std = sd(1);
    % one estimate of R and Kv per test (2 real equations, 2 unknowns)
    fprintf('\nSine tests (%d frequencies, %d used)\n', numel(ph.f), nnz(u_));
    fprintf('   f [Hz]  |X| [mm]  |I| [A]   R [ohm]  Kv [V s/m]   THD x   used\n');
    for q = 1:numel(ph.f)
        jw = 1j*2*pi*ph.f(q)*ph.X(q);
        x2 = [real(ph.I(q)) real(jw); imag(ph.I(q)) imag(jw)] \ [real(ph.V(q)); imag(ph.V(q))];
        fprintf('   %5.2f   %6.2f   %6.3f   %7.3f   %7.3f     %5.3f    %d\n', ph.f(q), ...
                abs(ph.X(q))*1e3, abs(ph.I(q)), x2(1), x2(2), ph.thd(q), ph.use(q));
    end
    fprintf('  global: R  = %.3f ohm,  Kv = %.3f +- %.3f V s/m\n', R_dy, Kv_dy, Kv_dy_std);
    fprintf('          Kf = %.3f +- %.3f N/A,  m1 = %.3f kg,  c1 = %.3f N s/m\n', ...
            Kf_dy, Kf_dy_std, m1_dy, c1_dy);
    fprintf('  (m1 from the free decays = %.3f kg, c1 = %.3f N s/m)\n', mech.m1, mech.c1);
end

%% 10. Identified actuator parameters and model
% Adopted values: $R$ and $V_b$ from the staircase (no motion, no back-EMF), $K_f$ from the
% staircase (static, independent of $m_1$), $K_v$ from the sine tests. The check
% $K_f \approx K_v$ validates both. $K_t = K_f r_p$ and $K_e = K_v r_p$ need the pinion
% radius: with the nominal $r_p$ they are compared with the datasheet. State-space model of
% carriage 1 with spring $k$ (states $x_1, \dot{x}_1$), input $V$ or $u$ ($V = V_{dc}u$):
%
% $$A = \begin{bmatrix}0 & 1\\ -k/m_1 & -(c_1 + K_f K_v/R)/m_1\end{bmatrix},\quad
% B_V = \begin{bmatrix}0\\ K_f/(R\,m_1)\end{bmatrix},\quad B_u = V_{dc}\,B_V$$
EL.R  = pickVal(R_st, R_dy);  EL.Vb = pickVal(Vb_st, 0);
EL.Kf = pickVal(Kf_st, Kf_dy);  EL.Kv = pickVal(Kv_dy, EL.Kf);
EL.cemf = EL.Kf*EL.Kv/EL.R;  EL.b = EL.Kf/EL.R;
fprintf('\nAdopted actuator parameters\n');
fprintf('  R  = %.3f ohm,  Vb = %.3f V\n', EL.R, EL.Vb);
fprintf('  Kf = %.3f N/A (static),  Kv = %.3f V s/m (dynamic),  Kf/Kv - 1 = %+.1f %%\n', ...
        EL.Kf, EL.Kv, 100*(EL.Kf/EL.Kv - 1));
fprintf('  Kf static vs dynamic: %+.1f %%\n', 100*(Kf_dy/Kf_st - 1));
fprintf('  with rp = %.4f m: Kt = %.4f N m/A, Ke = %.4f V s/rad (datasheet %.3f)\n', ...
        rp_nom, EL.Kf*rp_nom, EL.Kv*rp_nom, ds.Kt);
fprintf('  force per volt Kf/R = %.3f N/V,  back-EMF damping Kf Kv/R = %.3f N s/m\n', EL.b, EL.cemf);

m1 = mech.m1;  c1 = mech.c1;
if isnan(m1), m1 = m1_dy; c1 = c1_dy; end        % no free-decay data: use the sine fit
Amat = [0 1; -kT/m1, -(c1 + EL.cemf)/m1];
BV = [0; EL.b/m1];  Bu = Vdc*BV;  Cmat = [1 0];
fprintf('  carriage 1 + %s: fn = %.2f Hz, zeta = %.3f (motor driven), zeta = %.3f (motor open)\n', ...
        springTest, sqrt(kT/m1)/2/pi, (c1 + EL.cemf)/(2*sqrt(kT*m1)), c1/(2*sqrt(kT*m1)));

% measured vs model frequency response X/V and I/V
if ~isempty(ph.f)
    fp = logspace(log10(0.3), log10(12), 400)';  wp = 2*pi*fp;
    Gx = EL.b ./ (kT - m1*wp.^2 + 1j*wp*(c1 + EL.cemf));
    Gi = (1 - EL.Kv*1j*wp.*Gx)/EL.R;
    Hx = ph.X./ph.V;  Hi = ph.I./ph.V;
    wm = 2*pi*ph.f;  Gxm = EL.b ./ (kT - m1*wm.^2 + 1j*wm*(c1 + EL.cemf));
    Gim = (1 - EL.Kv*1j*wm.*Gxm)/EL.R;
    phGx = unwrap(angle(Gx))*180/pi;  phGi = unwrap(angle(Gi))*180/pi;
    phHx = (unwrap(angle(Gxm)) + angle(Hx./Gxm))*180/pi;        % measured, same branch
    phHi = (unwrap(angle(Gim)) + angle(Hi./Gim))*180/pi;
    figure('Name','Frequency response');
    subplot(2,2,1); loglog(fp, abs(Gx)*1e3, 'r-', ph.f, abs(Hx)*1e3, 'ko', 'LineWidth', 1); grid on;
    ylabel('|X_1/V| [mm/V]'); title('position');
    subplot(2,2,3); semilogx(fp, phGx, 'r-', ph.f, phHx, 'ko', 'LineWidth', 1);
    grid on; ylabel('phase [deg]'); xlabel('f [Hz]');
    subplot(2,2,2); loglog(fp, abs(Gi), 'r-', ph.f, abs(Hi), 'ko', 'LineWidth', 1); grid on;
    ylabel('|I/V| [A/V]'); title('current'); legend('model', 'measured', 'Location', 'southwest');
    subplot(2,2,4); semilogx(fp, phGi, 'r-', ph.f, phHi, 'ko', 'LineWidth', 1);
    grid on; ylabel('phase [deg]'); xlabel('f [Hz]');
end

%% 11. Time-domain validation
% Simulation of the complete model (driver saturation, $V_b$, back-EMF, viscous and Coulomb
% friction) with the recorded command $u$ as input, compared with the measured position and
% current. The simulation starts from the measured initial position at rest.
% $\mathrm{FIT}=100\,(1-\|y-\hat{y}\|/\|y-\bar{y}\|)$. The staircase and one sine test near
% the natural frequency are shown.
pv = struct('R', EL.R, 'Vb', EL.Vb, 'Kf', EL.Kf, 'Kv', EL.Kv, 'm', m1, 'c', c1, ...
            'Fc', mech.Fc1, 'k', kT, 'x0', F0_st/kT, 'Vdc', Vdc, 'uSat', uSat, 'v0', opt.vSmooth);
if isnan(pv.Fc), pv.Fc = 0; end
if isnan(pv.x0), pv.x0 = 0; end
nSt = find(strcmp(tType, 'stair'), 1);
nSi = [];
if ~isempty(ph.f), [~, q] = min(abs(ph.f - sqrt(kT/m1)/2/pi)); nSi = sn(q); end
vt = [nSt nSi];
if ~isempty(vt), figure('Name','Validation'); end
for q = 1:numel(vt)
    n = vt(q);
    kEn = find(abs(D(n).i) > 2*opt.iMin, 1);                   % motor enabled from here
    if isempty(kEn), kEn = 1; end
    en = double((1:numel(D(n).t))' >= max(kEn - 1, 1));
    simR = simulateActuator(pv, D(n).u, en, Ts, [], D(n).x(1));
    fx = 100*(1 - norm(D(n).x - simR.x)/norm(D(n).x - mean(D(n).x)));
    fi = 100*(1 - norm(D(n).i - simR.i)/norm(D(n).i - mean(D(n).i)));
    subplot(numel(vt), 2, 2*q - 1);
    plot(D(n).t, D(n).x*1e3, 'k', simR.t, simR.x*1e3, 'r--', 'LineWidth', 1); grid on;
    ylabel('x_1 [mm]'); title(sprintf('%s: FIT x = %.1f %%', testLog{n,1}, fx), 'Interpreter', 'none');
    subplot(numel(vt), 2, 2*q);
    plot(D(n).t, D(n).i, 'k', simR.t, simR.i, 'r--', 'LineWidth', 1); grid on;
    ylabel('i [A]'); title(sprintf('FIT i = %.1f %%', fi));
    fprintf('Validation %s: FIT x = %.1f %%, FIT i = %.1f %%\n', testLog{n,1}, fx, fi);
end
if ~isempty(vt)
    subplot(numel(vt), 2, 2*numel(vt) - 1); xlabel('t [s]'); legend('measured', 'model');
    subplot(numel(vt), 2, 2*numel(vt));     xlabel('t [s]');
end

%% 12. Save the results
LM_EL = EL;
LM_EL.Vdc = Vdc;  LM_EL.uSat = uSat;  LM_EL.i0 = i0;  LM_EL.rp_nom = rp_nom;
LM_EL.Kt = EL.Kf*rp_nom;  LM_EL.Ke = EL.Kv*rp_nom;
LM_EL.static  = struct('R', R_st, 'R_std', R_st_std, 'Vb', Vb_st, 'Kf', Kf_st, 'Kf_std', Kf_st_std, ...
                       'F0', F0_st, 'Fc', Fc_st);
LM_EL.dynamic = struct('R', R_dy, 'Kv', Kv_dy, 'Kv_std', Kv_dy_std, 'Kf', Kf_dy, 'Kf_std', Kf_dy_std, ...
                       'm1', m1_dy, 'c1', c1_dy);
LM_EL.model = struct('spring', springTest, 'k', kT, 'm1', m1, 'c1', c1, 'A', Amat, 'BV', BV, ...
                     'Bu', Bu, 'C', Cmat);
LM_EL.testLog = testLog;  LM_EL.synthetic = useSyntheticData;
resFile = fullfile(scriptDir, 'LM_elec_params.mat');
save(resFile, 'LM_EL');
fprintf('\nSaved in %s\n', resFile);

%% Local functions
function v = pickVal(a, b)
% a, or b when a is NaN.
v = a;  if isnan(a), v = b; end
end

function uA = suggestSineAmp(f, p, xT, iMax, uSat, doPrint)
% Amplitude of u for sine tests: |x1| ~ xT, |i| < iMax, dead band Vb compensated.
if nargin < 6, doPrint = true; end
uA = zeros(size(f));
if doPrint
    fprintf('   f [Hz]   A_u      predicted |x| [mm]   |i| [A]   (fn = %.2f Hz)\n', sqrt(p.k/p.m)/2/pi);
end
for q = 1:numel(f)
    w  = 2*pi*f(q);
    G  = (p.Kf/p.R) / (p.k - p.m*w^2 + 1j*w*(p.c + p.Kf*p.Kv/p.R));   % X/V
    IV = (1 - p.Kv*1j*w*G)/p.R;                                       % I/V
    AV = min(xT/abs(G), iMax/abs(IV)) + 4*p.Vb/pi;
    uA(q) = min(uSat, max(0.005, 0.005*round(AV/p.Vdc/0.005)));
    Ve = max(uA(q)*p.Vdc - 4*p.Vb/pi, 0);
    if doPrint
        fprintf('   %5.2f    %6.3f        %6.1f          %5.2f\n', f(q), uA(q), ...
                abs(G)*Ve*1e3, abs(IV)*Ve);
    end
end
end

function [theta, sd] = lsqStd(A, b)
% Linear least squares with standard deviations of the parameters.
theta = A \ b;
r = b - A*theta;  dof = max(numel(b) - numel(theta), 1);
sd = sqrt(diag((r'*r)/dof * inv(A'*A)));
end

function [Y, relRes] = phasor(t, y, w)
% Phasor Y = a - j b of y(t) ~ a0 + a cos(wt) + b sin(wt); relRes = residual / oscillation.
M = [ones(numel(t),1), cos(w*t(:)), sin(w*t(:))];
c = M \ y(:);
Y = c(2) - 1j*c(3);
r = y(:) - M*c;
relRes = norm(r) / max(norm(M(:,2:3)*c(2:3)), eps);
end

function d = simulateActuator(p, uSeq, en, Ts, noise, xInit)
% Carriage 1 + motor, command u held constant over each sample (ZOH), RK4 with Ts/10.
% noise = [] -> no noise and no quantisation (validation); otherwise synthetic recording.
if nargin < 6, xInit = p.x0; end
uSeq = uSeq(:);  en = en(:);  N = numel(uSeq);
nSub = 10;  h = Ts/nSub;
z = [xInit; 0];
X = zeros(N,1);  I = zeros(N,1);
for n = 1:N
    V = en(n) * p.Vdc * max(min(uSeq(n), p.uSat), -p.uSat);
    X(n) = z(1);  I(n) = en(n) * armature(p, V, z(2));
    for s = 1:nSub
        k1 = rhsActuator(p, z, V, en(n));         k2 = rhsActuator(p, z + h/2*k1, V, en(n));
        k3 = rhsActuator(p, z + h/2*k2, V, en(n));  k4 = rhsActuator(p, z + h*k3, V, en(n));
        z = z + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end
d.t = (0:N-1)'*Ts;  d.u = uSeq;
if isempty(noise)
    d.x = X;  d.i = I;
else
    d.x = round(X*noise.cpm);                                          % [counts]
    d.i = noise.iRes*round((I + noise.i0 + noise.iStd*randn(N,1))/noise.iRes);
end
end

function dz = rhsActuator(p, z, V, e)
% State derivative of carriage 1 + motor.
i  = e * armature(p, V, z(2));
dz = [z(2); (p.Kf*i - p.k*(z(1) - p.x0) - p.c*z(2) - p.Fc*tanh(z(2)/p.v0))/p.m];
end

function i = armature(p, V, v)
% Armature current with brush drop Vb (dead band) and back-EMF, L neglected.
e = V - p.Kv*v;
i = sign(e) * max(abs(e) - p.Vb, 0) / p.R;
end

function d = loadElecTest(fname, sig)
% Loads t, u, i, x1 from a .mat file saved after a run of the quick-start model.
S = load(fname);
[t, x] = getSignal(S, sig.x, fname);
[ti, i] = getSignal(S, sig.i, fname);
[tu, u] = getSignal(S, sig.u, fname);
if size(x,2) > 1, x = x(:,1); end                 % x1 if the three encoders are logged
d.t = t;  d.x = x;
d.i = interp1(ti, i(:,1), t, 'previous', 'extrap');
d.u = interp1(tu, u(:,1), t, 'previous', 'extrap');
end

function [t, y] = getSignal(S, name, fname)
% Accepts a timeseries, a "Structure With Time" or an array (with a vector t in the file).
if ~isfield(S, name), error('%s: variable %s not found', fname, name); end
v = S.(name);
if isa(v, 'timeseries')
    t = v.Time;  y = squeeze(v.Data);
elseif isstruct(v) && isfield(v, 'time') && isfield(v, 'signals')
    t = v.time;  y = v.signals(1).values;
elseif isnumeric(v) && isfield(S, 't')
    t = S.t;  y = v;
else
    error('%s: format of %s not recognised', fname, name);
end
t = double(t(:));  y = double(y);
if size(y,1) ~= numel(t), y = y.'; end
end
