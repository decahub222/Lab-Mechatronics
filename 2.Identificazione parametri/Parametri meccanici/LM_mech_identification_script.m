%% Linear Masses - Identification of carriage masses and spring stiffnesses
% LAB Mechatronics, Project 1 (Linear Masses / spring-mass chain). Mechanical parameter
% identification from free-decay tests on the three carriages and the three spring kits, dashpot
% removed.

%% 1. Model used for identification
% Each test isolates one carriage $i$ ($i = 1,2,3$) connected to a fixed point through one spring
% $j$ (spring kit $j$). The other carriages are clamped or disconnected, the dashpot is removed
% and the motor is not driven. The equation of motion is
%
% $$(m_i+M_w)\,\ddot{x}+c\,\dot{x}+F_c\,\mathrm{sign}(\dot{x})+k_j\,x=0$$
%
% where $m_i$ is the equivalent moving mass of carriage $i$ (carriage, encoder rack and pinion;
% for carriage 1 also the drive rack, the pinion and the motor rotor inertia reflected as
% $J_m/r_p^2$), $M_w$ is the added brass mass, $c$ is an equivalent viscous damping coefficient
% and $F_c$ a Coulomb friction force. The undamped natural frequency is
%
% $$\omega_n^2=\frac{k_j}{m_i+M_w}\quad\Rightarrow\quad\frac{1}{\omega_n^2}=\frac{m_i}{k_j}+\frac{1}{k_j}\,M_w$$
%
% so $1/\omega_n^2$ is linear in the added mass: with at least two different $M_w$ on the same
% carriage-spring pair, slope and intercept give $k_j$ and $m_i$. Since the same carriage is
% tested with different springs and the same spring on different carriages, all the tests are
% combined in one linear least-squares problem (equation-error form, residual in kg):
%
% $$m_i-\frac{1}{\omega_n^2}\,k_j=-M_w$$
%
% Damping is estimated from the peak-to-peak amplitudes $p_h$ between consecutive extrema (half
% cycles). With pure viscous damping $p_{h+1}=r\,p_h$ with $r=e^{-\delta/2}$ ($\delta$ =
% logarithmic decrement); with pure Coulomb friction $p_{h+1}=p_h-\Delta$ with $\Delta=4F_c/k_j$
% (linear decay, period not affected). Both effects are captured by the linear regression
%
% $$p_{h+1}=r\,p_h-\Delta$$
%
% from which $\zeta=\delta/\sqrt{4\pi^2+\delta^2}$, $\omega_n=\omega_d/\sqrt{1-\zeta^2}$,
% $c=2\zeta\omega_n(m_i+M_w)$ and $F_c=k_j\Delta/4$.

%% Test protocol (lab session)
% Preparation. Remove the dashpot. Set the travel stops of the tested carriage at about +-3 cm
% and check that the carriage slides freely. Mount only one spring on the tested carriage $i$,
% between the carriage and a fixed point (base plate, or an adjacent carriage clamped with its
% stops). Note the label of the spring kit and the weights mounted.
% Motor. Carriage 1 is always coupled to the drive rack and motor. Keep the motor disabled
% (enable = 0 in quick_start_linear_masses_poliard_v2.slx) in all the free-decay tests. Check
% once whether the decay of carriage 1 changes between enable = 0 and enable = 1 with u = 0: if
% it does, the driver short-circuits the motor and adds back-EMF damping, so keep the same state
% in all the tests and report it.
% Encoder zero. With the carriage at rest (spring unloaded), reset the encoders (reset switch 1
% then 0) before each series.
% Free-decay test. Start the recording, push the carriage by 15-25 mm with a ruler or pencil (not
% with the fingers in the mechanism), hold it still for about 1 s, release it and record until it
% stops (10-15 s). Save one .mat file per test, name it as in the test log (e.g. C1_S2_w13_r2.mat
% = carriage 1, spring S2, weights #1 and #3, repetition 2).
% Test matrix (suggested). Added-mass levels with the three weights: 0, #3, #1, #1+#3, #1+#2+#3.
% Carriage 1 with each of the three springs at all 5 levels; carriages 2 and 3 with one spring at
% all 5 levels, plus one other spring at 2 levels (cross-check); 2-3 repetitions per condition.
% If carriage 1 with the softest spring stops after one or two oscillations (friction of rack,
% pinion and motor), use the largest initial displacement allowed by the stops: those tests are
% still used, with a lower weight.

%% 2. Settings
% Set useSyntheticData = true to run the whole pipeline on simulated tests (to check the code
% before the lab session, no bench needed). Set it to false to process the real recordings.
% Spring stiffnesses measured statically (spring hanging vertically, known masses hung at its
% end, elongation measured): $k=\Delta(mg)/\Delta l$. Enter the value of each spring in kStatic
% (label -> N/m). If you also enter the raw data of the static test in staticTest, $k$ and its
% standard deviation are recomputed by least squares (slope of $m g$ vs elongation) and replace
% the value in kStatic. kForModel selects which stiffness is used for the damping, friction and
% validation sections: static (measured $k$, mass from $m_i=k/\omega_n^2-M_w$, weighted mean over
% the tests) or dynamic (mass and stiffness from the free-decay fit of Section 7).
clear; close all; clc

useSyntheticData = false;    % true: simulated tests (code check) | false: real recordings

% Brass weights, measured [kg]: weight #1, #2, #3
mBrass = [488.90 491.50 241.30]*1e-3;

% Folder of this script: recordings are read from, and results saved to, this folder
% (not the MATLAB current folder)
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir) || ~isempty(strfind(mfilename, 'LiveEditorEvaluationHelper'))
    try
        scriptDir = fileparts(matlab.desktop.editor.getActiveFilename);
    catch
        scriptDir = pwd;
    end
end
dataFolder = fullfile(scriptDir, 'data_identification');   % one .mat file per test
fprintf('Script folder: %s\n', scriptDir);

% Stiffness measured statically [N/m] (spring label -> value); add the other kits here
kStatic = containers.Map({'S1','S2','S3'}, {285.70, 557.09, 209.86});

% Optional raw data of the static test (one field per spring label):
%   staticTest.S1.m_kg  = [ ... ];   % hung masses [kg]
%   staticTest.S1.dl_mm = [ ... ];   % measured elongations [mm]
staticTest = struct();

kForModel = 'dynamic';       % 'static' | 'dynamic'
g = 9.81;                   % [m/s^2]

kStatic_std = containers.Map('KeyType','char','ValueType','double');
fs = fieldnames(staticTest);
for q = 1:numel(fs)
    d = staticTest.(fs{q});
    [P, S] = polyfit(d.dl_mm(:)*1e-3, d.m_kg(:)*g, 1);          % F = k*dl + F0
    covP = (S.normr^2/max(S.df,1)) * inv(S.R) * inv(S.R)';
    kStatic(fs{q}) = P(1);  kStatic_std(fs{q}) = sqrt(covP(1,1));
    fprintf('Static test %s: k = %.1f +- %.2f N/m (%d points)\n', fs{q}, P(1), sqrt(covP(1,1)), numel(d.m_kg));
end

%% 3. Encoder calibration (counts to metres)
% The quick-start model quick_start_linear_masses_poliard_v2.slx outputs the positions in encoder
% counts. Natural frequencies do not depend on this conversion, but amplitudes, $F_c$ and all the
% later models do. Calibration test: motor disabled, move each carriage by hand to a few known
% positions read on the ruler of the bench (e.g. -20, -10, 0, 10, 20 mm) and note the counts at
% each position. Fill pos_mm and counts below. If a carriage is left empty, the nominal value of
% the ECP Model 210 manual is used (1604.1 counts/cm, 4x quadrature decoding): the decoding used
% by the PoliArd board must be verified with this test.
cpm_nominal = 1604.1*100;    % [counts/m] ECP Model 210 manual - to be verified on PoliArd

calib = struct('pos_mm', {[], [], []}, 'counts', {[], [], []});
% example (replace with your readings):
calib(1).pos_mm = [-20 -10 0 10 20];
calib(1).counts = [ -4436 -2242 -18 2217 4413 ];
calib(2).pos_mm = [-20 -10 0 10 20];
calib(2).counts = [ -4210 -1953 232 2450 4650];
calib(3).pos_mm = [-20 -10 0 10 20];
calib(3).counts = [ -4453 -2158 1 2231 4450];

cpm = zeros(1,3);
for i = 1:3
    if numel(calib(i).pos_mm) >= 2
        P = polyfit(calib(i).pos_mm(:)*1e-3, calib(i).counts(:), 1);
        cpm(i) = P(1);
        fprintf('Carriage %d: %9.1f counts/m (calibrated; nominal %9.1f)\n', i, cpm(i), cpm_nominal);
    else
        cpm(i) = cpm_nominal;
        fprintf('Carriage %d: %9.1f counts/m (NOMINAL - not calibrated)\n', i, cpm(i));
    end
end

%% 4. Test log
% With autoLog = true the list is built from the names of the files in data_identification
% (C<carriage>_<spring>_w<weights>_r<repetition>.mat, e.g. C1_S2_w13_r1.mat; w0 = no weight);
% files with other names are skipped. With autoLog = false, write the list by hand, one row per
% recording: file name, carriage (1-3), spring label (any name you give to the three kits, e.g.
% S1, S2, S3 written on the kit), indices of the brass weights mounted on the carriage (empty =
% no weight; e.g. [1 3] = weights #1 and #3). Each .mat file must contain the encoder signal
% saved from Simulink in one of these forms: a "Structure With Time" variable (To Workspace
% block), a timeseries, or two vectors t [s] and x [counts]. If the signal has 3 columns (x1, x2,
% x3), the column of the tested carriage is used.
% true: the test log is built automatically from the file names in dataFolder
% (names like C1_S2_w13_r1.mat = carriage 1, spring S2, weights #1 and #3, repetition 1)
autoLog = true;

testLog = {
%   file                  carriage  spring   weights
    'C1_S1_w0_r1.mat',    1,        'S1',    []
    'C1_S1_w3_r1.mat',    1,        'S1',    3
    'C1_S1_w1_r1.mat',    1,        'S1',    1
    'C1_S1_w13_r1.mat',   1,        'S1',    [1 3]
    'C1_S1_w123_r1.mat',  1,        'S1',    [1 2 3]
    % ... add all the recordings here
    };

if useSyntheticData
    testLog = suggestedTestMatrix(2);   % same structure, 2 repetitions per condition
elseif autoLog
    testLog = testLogFromFolder(dataFolder);
end

nTests = size(testLog, 1);
carr   = cell2mat(testLog(:,2));
sprLbl = testLog(:,3);
Mw     = cellfun(@(w) sum(mBrass(w)), testLog(:,4));
[springs, ~, spr] = unique(sprLbl);          % spring labels -> indices
cars = unique(carr)';
fprintf('%d tests, carriages: %s, springs: %s\n', nTests, mat2str(cars), strjoin(springs', ', '));

%% 5. Synthetic data (only for code check)
% The values below are ARBITRARY, used only to generate fake recordings with the same sampling
% time (0.01 s) and quantisation of the real bench. They are not estimates of the real
% parameters. This section does nothing when useSyntheticData = false.
if useSyntheticData
    rng(1);
    truth.m  = [2.40 1.20 1.25];                       % [kg]   arbitrary
    truth.k  = containers.Map({'S1','S2','S3'}, {180, 450, 790});   % [N/m] arbitrary
    truth.c  = [1.5 0.6 0.6];                          % [N s/m] arbitrary
    truth.Fc = [0.40 0.15 0.15];                        % [N]    arbitrary
    kStatic  = containers.Map({'S1','S2','S3'}, {180, 450, 790});   % consistent with truth
    synth = cell(nTests, 1);
    for n = 1:nTests
        i = carr(n);
        p = struct('m', truth.m(i) + Mw(n), 'k', truth.k(sprLbl{n}), ...
                   'c', truth.c(i), 'Fc', truth.Fc(i));
        synth{n} = simulateFreeDecay(p, 0.01, 12, 0.02*(0.8 + 0.4*rand), cpm(i));
    end
end

%% 6. Free-decay analysis of every test
% For each recording: conversion to metres, start of the free motion (first crossing of the rest
% position after the hold, so pushing and holding by hand are ignored), detection of the
% alternating extrema (with a hysteresis threshold, robust to encoder quantisation) and
% sub-sample refinement of their times. The damped period comes from a linear fit of the extremum
% times (half period = slope), using only the half cycles with amplitude above opts.minAmp_mm
% (column nHalfT): at small amplitude the half period gets shorter, because the friction of
% bearings, rack and motor behaves like an additional spring (pre-sliding friction), especially
% on carriage 1. The ECP procedure gives the same advice (use only oscillations with amplitude
% above about 1000 counts). The damping comes from the amplitude regression of Section 1, using
% all the half cycles.
opts.hystFrac = 0.03;    % hysteresis threshold, fraction of the initial amplitude
opts.minFrac  = 0.05;    % stop when peak-to-peak < minFrac * initial peak-to-peak
opts.minHalf  = 2;       % minimum number of half cycles used for the period
opts.minAmp_mm = 5;      % [mm] only half cycles with amplitude above this are used for the
                         % period: at small amplitude the bearing/motor friction adds stiffness

R = repmat(struct('wd',NaN,'wn',NaN,'zeta',NaN,'r',NaN,'Delta',NaN,'Td',NaN,'Td_std',NaN, ...
                  'nHalf',0,'nHalfT',0,'tExt',[],'xExt',[],'xeq',NaN,'t',[],'x',[],'valid',false,'note',''), nTests, 1);

fprintf('\n  #  car spring  Mw[g]  nHalf nHalfT   fd[Hz]   std(Td)[ms]   zeta     Delta[mm]\n');
for n = 1:nTests
    if useSyntheticData
        t = synth{n}.t;  xc = synth{n}.x;
    else
        [t, xc] = loadTest(fullfile(dataFolder, testLog{n,1}), carr(n));
    end
    x = xc / cpm(carr(n));                   % [m]
    R(n) = analyseFreeDecay(t, x, opts);
    fprintf('%3d   %d   %-5s %6.1f   %3d   %3d   %7.4f   %8.2f     %7.4f   %8.3f  %s%s\n', n, carr(n), ...
        sprLbl{n}, Mw(n)*1e3, R(n).nHalf, R(n).nHalfT, R(n).wd/2/pi, R(n).Td_std*1e3, R(n).zeta, ...
        R(n).Delta*1e3, R(n).note, repmat('<-- NOT VALID', 1, ~R(n).valid));
end
valid = [R.valid]';

% example of a free decay per carriage (first valid test)
figure('Name','Free decay examples');
for q = 1:numel(cars)
    n = find(carr == cars(q) & valid, 1);
    if isempty(n), continue; end
    subplot(numel(cars), 1, q);
    plot(R(n).t, R(n).x*1e3, 'k', R(n).tExt, R(n).xExt*1e3, 'ro', 'LineWidth', 1);
    grid on; ylabel('x [mm]');  xlim([0, R(n).tExt(end) + 1]);
    title(sprintf('Carriage %d, spring %s, M_w = %.0f g', carr(n), sprLbl{n}, Mw(n)*1e3));
end
xlabel('t [s]');

%% 7. Global least-squares estimate of masses and stiffnesses
% Unknowns: $\theta=[m_1\;m_2\;m_3\;k_{S1}\;k_{S2}\;k_{S3}]$ (only those actually tested), one
% equation per valid test. Tests with few oscillations (e.g. carriage 1 with the soft spring,
% where friction stops the motion quickly) give a less accurate period, so each equation is
% weighted by the inverse of its expected standard deviation, assuming the same timing
% uncertainty on every extremum: $\sigma_e\propto(m_i+M_w)/(T_d\,n_h^{3/2})$, with $n_h$ the
% number of half cycles (two passes: the first, unweighted, provides $m_i$). Standard deviations:
% $\mathrm{Cov}(\hat\theta)=\hat\sigma^2(A^TWA)^{-1}$.
nC = numel(cars);  nS = numel(springs);
A = zeros(nTests, nC + nS);  b = -Mw;
for n = 1:nTests
    A(n, carr(n) == cars)  = 1;
    A(n, nC + spr(n))      = -1/R(n).wn^2;
end
A = A(valid,:);  b = b(valid);

m_id = NaN(1,3);  m_std = NaN(1,3);  k_id = NaN(1,nS);  k_std = NaN(1,nS);
if rank(A) < size(A,2)
    msg = ['Masses and stiffnesses not identifiable from the free decays alone: every ' ...
           'carriage-spring group needs one pair tested with two different added masses.'];
    if strcmp(kForModel, 'dynamic'), error(msg); end
    warning('%s Only the static stiffness will be used.', msg);
else
Td = [R(valid).Td]';  nh = [R(valid).nHalfT]';  cv = carr(valid);  Mv = Mw(valid);
w  = ones(size(b));
for pass = 1:2                                   % 1: unweighted, 2: weighted
    theta = (w.*A) \ (w.*b);
    mi = zeros(1,3);  mi(cars) = theta(1:nC);
    w  = Td.*nh.^1.5 ./ (mi(cv)' + Mv);
    w  = w / mean(w);
end
res    = b - A*theta;                           % residuals [kg]
sigma2 = sum((w.*res).^2) / (numel(b) - numel(theta));
stdTh  = sqrt(diag(sigma2 * inv(A'*(w.^2.*A))));

m_id(cars) = theta(1:nC);  m_std(cars) = stdTh(1:nC);
k_id = theta(nC+1:end)';   k_std = stdTh(nC+1:end)';

fprintf('\nIdentified parameters (global LS, %d valid tests, rms residual %.1f g)\n', ...
        numel(b), sqrt(mean(res.^2))*1e3);
for q = 1:nC
    fprintf('  m%d      = %7.4f +- %.4f kg\n', cars(q), m_id(cars(q)), m_std(cars(q)));
end
for s = 1:nS
    fprintf('  k_%-5s = %7.1f +- %.1f N/m\n', springs{s}, k_id(s), k_std(s));
end
end

%% 7b. Static stiffness: comparison and carriage masses
% With the statically measured $k_j$, every single free-decay test gives the carriage mass
% directly:
%
% $$m_i=\frac{k_j}{\omega_n^2}-M_w$$
%
% The values from the different added masses must be the same within the scatter: a trend of
% $m_i$ with $M_w$ means that $k_j$ static and the dynamics are not consistent (e.g. spring
% preload or nonlinearity, friction during the static test). The comparison between static and
% dynamic $k_j$ is an independent check of the two methods. Note: the dynamic mass also contains
% about 1/3 of the spring mass, the static test does not.
kS = NaN(1,nS);  kS_std = NaN(1,nS);
for s = 1:nS
    if isKey(kStatic, springs{s}), kS(s) = kStatic(springs{s}); end
    if isKey(kStatic_std, springs{s}), kS_std(s) = kStatic_std(springs{s}); end
end

fprintf('\n  spring   k static [N/m]    k dynamic [N/m]    difference\n');
for s = 1:nS
    fprintf('  %-6s   %7.1f %s   %7.1f +- %5.1f   %+6.1f %%\n', springs{s}, kS(s), ...
        repmat(sprintf('+- %4.1f', kS_std(s)), 1, ~isnan(kS_std(s))), ...
        k_id(s), k_std(s), 100*(k_id(s) - kS(s))/kS(s));
end

m_st = NaN(nTests,1);                          % carriage mass from static k, per test
for n = find(valid)'
    m_st(n) = kS(spr(n))/R(n).wn^2 - Mw(n);
end
m_static = NaN(1,3);  m_static_std = NaN(1,3);
figure('Name','Carriage mass from static k'); hold on; grid on;
col = lines(nC);  hm = [];  lg = {};
for q = 1:nC
    sel = ~isnan(m_st) & carr == cars(q);
    if ~any(sel), continue; end
    wq = ([R(sel).Td]'.*[R(sel).nHalfT]'.^1.5 ./ (m_st(sel) + Mw(sel))).^2;   % inverse variance
    m_static(cars(q)) = sum(wq.*m_st(sel))/sum(wq);  m_static_std(cars(q)) = std(m_st(sel));
    hm(end+1) = plot(Mw(sel)*1e3, m_st(sel), 'o', 'Color', col(q,:), 'LineWidth', 1);
    plot([0 max(Mw)]*1e3, m_static(cars(q))*[1 1], '-',  'Color', col(q,:));
    plot([0 max(Mw)]*1e3, m_id(cars(q))*[1 1],     '--', 'Color', col(q,:));
    lg{end+1} = sprintf('carriage %d', cars(q));
    fprintf('Carriage %d: m = %.4f +- %.4f kg from static k (%d tests)', ...
        cars(q), m_static(cars(q)), m_static_std(cars(q)), nnz(sel));
    if numel(unique(Mw(sel))) >= 2
        P = polyfit(Mw(sel), m_st(sel), 1);
        fprintf('; trend with M_w: %+.3f kg/kg', P(1));
    end
    fprintf('\n');
end
xlabel('M_w [g]'); ylabel('m_i [kg]'); legend(hm, lg);
title('markers: k_{static}/\omega_n^2 - M_w,  solid: mean,  dashed: dynamic fit');

% parameters used in the following sections
switch kForModel
    case 'static'
        m_use = m_static;  k_use = kS;
        m_use(isnan(m_use)) = m_id(isnan(m_use));   % fallback where no static k
        k_use(isnan(k_use)) = k_id(isnan(k_use));
    case 'dynamic'
        m_use = m_id;  k_use = k_id;
end
fprintf('Parameters used below (%s): m = %s kg, k = %s N/m\n', kForModel, ...
        mat2str(m_use(cars), 4), mat2str(k_use, 4));

%% 8. Cross-check: pair-by-pair regression
% Each carriage-spring pair tested with at least two different added masses gives its own
% estimate of $m_i$ and $k_j$ (straight line $1/\omega_n^2$ vs $M_w$). The same $k_j$ must come
% out from different carriages and the same $m_i$ from different springs: large discrepancies
% point to a wrong test log, a spring touching something, or a non-negligible spring mass.
figure('Name','1/wn^2 vs added mass'); hold on; grid on;
col = lines(nC*nS);  leg = {};  hd = [];  q = 0;
fprintf('\n  pair            m_i [kg]    k_j [N/m]   (pair-by-pair)\n');
for ic = 1:nC
    for s = 1:nS
        sel = valid & carr == cars(ic) & spr == s;
        if nnz(sel) == 0, continue; end
        q = q + 1;
        y = 1 ./ [R(sel).wn]'.^2;
        hd(q) = plot(Mw(sel)*1e3, y*1e3, 'o', 'Color', col(q,:), 'LineWidth', 1);
        Mp = linspace(0, max(Mw), 2);
        plot(Mp*1e3, (m_id(cars(ic)) + Mp)/k_id(s)*1e3, '-', 'Color', col(q,:));
        leg{q} = sprintf('carriage %d - %s', cars(ic), springs{s});
        if numel(unique(Mw(sel))) >= 2
            P = polyfit(Mw(sel), y, 1);
            fprintf('  C%d - %-6s     %7.4f     %7.1f\n', cars(ic), springs{s}, P(2)/P(1), 1/P(1));
        end
    end
end
xlabel('M_w [g]'); ylabel('1/\omega_n^2 [ms^2]'); legend(hd, leg, 'Location', 'northwest');
title('markers: tests, lines: global LS fit');

%% 9. Damping and friction
% Equivalent viscous damping $c$ and Coulomb friction $F_c$ of every valid test, using $m_i$ and
% $k_j$ selected by kForModel. Carriage 1 is expected to show more friction (drive rack, pinion
% and motor). If $F_c$ grows with $M_w$, the friction depends on the normal load on the bearings
% ($F_c\approx\mu(m_i+M_w)g$).
c_eq = NaN(nTests,1);  Fc = NaN(nTests,1);
for n = find(valid)'
    mt = m_use(carr(n)) + Mw(n);
    if isempty(R(n).note), c_eq(n) = 2*R(n).zeta*R(n).wn*mt; end   % NaN if Coulomb only
    Fc(n)   = k_use(spr(n))*R(n).Delta/4;
end

figure('Name','Damping and friction');
mk = 'osd';
full = ~isnan(c_eq);                  % tests with the full (viscous + Coulomb) regression
c_car = NaN(1,3);  Fc_car = NaN(1,3);  % mean per carriage (saved)
col = lines(nC);  h1 = [];  h2 = [];
for q = 1:nC
    sel = valid & carr == cars(q);
    subplot(1,2,1); hold on;
    h1(q) = plot(Mw(sel)*1e3, c_eq(sel), mk(q), 'Color', col(q,:), 'LineWidth', 1);
    subplot(1,2,2); hold on;
    h2(q) = plot(Mw(sel & full)*1e3, Fc(sel & full), mk(q), 'Color', col(q,:), 'LineWidth', 1);
    plot(Mw(sel & ~full)*1e3, Fc(sel & ~full), 'x', 'Color', col(q,:), 'LineWidth', 1);
    c_car(cars(q)) = mean(c_eq(sel & full));  Fc_car(cars(q)) = mean(Fc(sel & full));
    fprintf('Carriage %d:  c = %.3f +- %.3f N s/m,   Fc = %.3f +- %.3f N   (%d tests)\n', ...
        cars(q), mean(c_eq(sel & full)), std(c_eq(sel & full)), ...
        mean(Fc(sel & full)), std(Fc(sel & full)), nnz(sel & full));
    if any(sel & ~full)
        fprintf('             Coulomb-only tests (x markers): Fc = %.3f +- %.3f N (%d tests)\n', ...
            mean(Fc(sel & ~full)), std(Fc(sel & ~full)), nnz(sel & ~full));
    end
end
lg = arrayfun(@(i) sprintf('carriage %d', i), cars, 'UniformOutput', false);
subplot(1,2,1); grid on; xlabel('M_w [g]'); ylabel('c [N s/m]'); legend(h1, lg);
subplot(1,2,2); grid on; xlabel('M_w [g]'); ylabel('F_c [N]');   legend(h2, lg);

%% 10. Time-domain validation
% Simulation of the identified model (the sign function is smoothed with $\tanh(\dot{x}/v_0)$)
% from the first extremum after release, compared with the measurement. Fit index:
% $\mathrm{FIT}=100\,(1-\|x-\hat{x}\|/\|x-\bar{x}\|)$. One test per carriage-spring pair is
% shown.
v0 = 1e-3;    % [m/s] smoothing velocity of the Coulomb term
pairs = unique([carr(valid) spr(valid)], 'rows');
nP = size(pairs,1);  nCol = min(nP, 2);  nRow = ceil(nP/nCol);
figure('Name','Validation');
for q = 1:size(pairs,1)
    n  = find(valid & carr == pairs(q,1) & spr == pairs(q,2), 1);
    mt = m_use(carr(n)) + Mw(n);  k = k_use(spr(n));
    tEnd = R(n).tExt(end) + 0.5;                                % decay window
    sel  = R(n).t > R(n).tExt(1) & R(n).t <= tEnd;
    tm = R(n).t(sel) - R(n).tExt(1);   xm = R(n).x(sel) - R(n).xeq;
    cn = c_eq(n);  if isnan(cn), cn = 0; end
    f  = @(t,z) [z(2); (-k*z(1) - cn*z(2) - Fc(n)*tanh(z(2)/v0))/mt];
    [~, z] = ode45(f, [0; tm], [R(n).xExt(1) - R(n).xeq; 0], odeset('RelTol',1e-7,'AbsTol',1e-10));
    z = z(2:end,:);                                             % drop the initial instant
    fit = 100*(1 - norm(xm - z(:,1))/norm(xm - mean(xm)));
    subplot(nRow, nCol, q);
    plot(tm, xm*1e3, 'k', tm, z(:,1)*1e3, 'r--', 'LineWidth', 1); grid on;
    ylabel('x [mm]');
    title(sprintf('C%d-%s, M_w=%.0f g, FIT=%.1f%%', carr(n), sprLbl{n}, Mw(n)*1e3, fit));
    if q > nP - nCol, xlabel('t [s]'); end
end
legend('measured', 'model');

%% 11. Save the results
LM_ID.kForModel = kForModel; LM_ID.m_use = m_use;     LM_ID.k_use = k_use;   % used for the model
LM_ID.m_static = m_static;  LM_ID.m_static_std = m_static_std;  LM_ID.k_static = kS;
LM_ID.m        = m_id;      LM_ID.m_std   = m_std;     % [kg]    dynamic fit, carriages 1-3
LM_ID.springs  = springs';  LM_ID.k       = k_id;      LM_ID.k_std = k_std;   % [N/m]
LM_ID.c_carriage = c_car;   LM_ID.Fc_carriage = Fc_car; % [N s/m], [N] mean per carriage
LM_ID.c        = c_eq;      LM_ID.Fc      = Fc;        % per test
LM_ID.cpm      = cpm;       LM_ID.mBrass  = mBrass;    LM_ID.testLog = testLog;
LM_ID.synthetic = useSyntheticData;
resFile = fullfile(scriptDir, 'LM_mech_params.mat');
save(resFile, 'LM_ID');
fprintf('\nSaved in %s\n', resFile);
fprintf('  masses   m1 m2 m3 [kg]  : %s\n', mat2str(LM_ID.m_use, 4));
fprintf('  springs  %s [N/m] : %s\n', strjoin(LM_ID.springs, ' '), mat2str(LM_ID.k_use, 4));
fprintf('  c  per carriage [N s/m] : %s\n', mat2str(LM_ID.c_carriage, 3));
fprintf('  Fc per carriage [N]     : %s\n', mat2str(LM_ID.Fc_carriage, 3));

%% Local functions
function r = analyseFreeDecay(t, x, opts)
% Free-decay analysis: extrema, damped period, amplitude regression.
t = t(:);  x = x(:);
r = struct('wd',NaN,'wn',NaN,'zeta',NaN,'r',NaN,'Delta',NaN,'Td',NaN,'Td_std',NaN, ...
           'nHalf',0,'nHalfT',0,'tExt',[],'xExt',[],'xeq',NaN,'t',t,'x',x,'valid',false,'note','');
xrest = median(x(end - round(0.1*numel(x)) + 1:end));      % final rest position
xr = x - xrest;
[~, s] = max(abs(xr));                     % a point of the hold phase (hand)
sg = sign(xr(s));  A0 = abs(xr(s));
% first crossing of the rest position after the hold: the free motion has started.
% Everything before it (pushing, holding, hand wiggles) is ignored.
c = s - 1 + find(sg*xr(s:end) < 0, 1);
if isempty(c), return; end
h  = opts.hystFrac * A0;
idx = alternatingExtrema(x(c:end), h, sg < 0) + c - 1;
if numel(idx) < 2, return; end
[te, xe] = refineExtrema(t, x, idx);      % all of them are dynamic extrema
p  = abs(diff(xe));                       % peak-to-peak amplitudes
last = find(p < opts.minFrac * p(1), 1);  % stop when the oscillation has died out
if ~isempty(last), te = te(1:last);  xe = xe(1:last);  p = p(1:last-1); end
nh = numel(te) - 1;
r.nHalf = nh;  r.tExt = te;  r.xExt = xe;
% period only from the large-amplitude part of the decay (|x - x_rest| > minAmp)
kT = find(abs(xe - xrest) < opts.minAmp_mm*1e-3, 1) - 1;
if isempty(kT), kT = numel(te); end
nT = kT - 1;  r.nHalfT = nT;
if nT < opts.minHalf, r.note = 'too few large oscillations'; return; end
% damped period: extremum times vs half-cycle index
h_idx = (0:nT)';
[P, S] = polyfit(h_idx, te(1:kT), 1);
r.Td = 2*P(1);
covP = (S.normr^2 / max(S.df,1)) * inv(S.R) * inv(S.R)';
r.Td_std = 2*sqrt(covP(1,1));
r.wd = 2*pi / r.Td;
% amplitude regression p(h+1) = r p(h) - Delta
if numel(p) < 4                                % too few half cycles: Coulomb only
    sol = [1; mean(p(1:end-1) - p(2:end))];
    r.note = 'few cycles: Coulomb only';
else
    M = [p(1:end-1), -ones(numel(p)-1, 1)];
    sol = M \ p(2:end);
    if sol(2) < 0                              % no Coulomb term
        sol = [p(1:end-1) \ p(2:end); 0];
    end
    if sol(1) > 1                              % no viscous term
        sol = [1; mean(p(1:end-1) - p(2:end))];
    end
end
r.r = sol(1);  r.Delta = sol(2);
delta  = max(0, -2*log(r.r));
r.zeta = delta / sqrt(4*pi^2 + delta^2);
r.wn   = r.wd / sqrt(1 - r.zeta^2);
r.xeq  = mean((xe(1:end-1) + xe(2:end))/2);    % centre of the oscillation
r.valid = true;
end

function idx = alternatingExtrema(x, h, startWithMax)
% Alternating maxima/minima with hysteresis h (robust to quantisation plateaus).
idx = [];  mx = -Inf;  mn = Inf;  imx = 1;  imn = 1;  lookMax = startWithMax;
for k = 1:numel(x)
    if x(k) > mx, mx = x(k); imx = k; end
    if x(k) < mn, mn = x(k); imn = k; end
    if lookMax && x(k) < mx - h
        idx(end+1,1) = imx;  mn = x(k);  imn = k;  lookMax = false;
    elseif ~lookMax && x(k) > mn + h
        idx(end+1,1) = imn;  mx = x(k);  imx = k;  lookMax = true;
    end
end
end

function [te, xe] = refineExtrema(t, x, idx)
% Sub-sample time of each extremum: centre of the plateau or parabolic interpolation.
te = zeros(size(idx));  xe = zeros(size(idx));  n = numel(x);
for q = 1:numel(idx)
    j = idx(q);  j2 = j;
    while j2 < n && x(j2+1) == x(j), j2 = j2 + 1; end    % plateau end
    if j2 > j || j == 1 || j == n
        te(q) = mean(t([j j2]));  xe(q) = x(j);
    else
        y1 = x(j-1); y2 = x(j); y3 = x(j+1);
        den = y1 - 2*y2 + y3;
        d = 0;  if den ~= 0, d = 0.5*(y1 - y3)/den; end
        d = max(min(d, 0.5), -0.5);
        te(q) = t(j) + d*(t(j+1) - t(j-1))/2;
        xe(q) = y2 - 0.25*(y1 - y3)*d;
    end
end
end

function [t, x] = loadTest(fname, carriage)
% Loads t [s] and x [counts] from a .mat file saved from Simulink.
S = load(fname);  f = fieldnames(S);
if isfield(S, 't') && isfield(S, 'x')
    t = S.t;  X = S.x;
else
    t = [];  X = [];
    for q = 1:numel(f)
        v = S.(f{q});
        if isa(v, 'timeseries')
            t = v.Time;  X = squeeze(v.Data);  break
        elseif isstruct(v) && isfield(v, 'time') && isfield(v, 'signals')
            t = v.time;  X = v.signals(1).values;  break
        end
    end
    if isempty(t), error('%s: no t/x, timeseries or Structure With Time found', fname); end
end
if size(X,2) >= carriage && size(X,2) > 1, X = X(:, carriage); end
t = double(t(:));  x = double(X(:));
end

function tl = suggestedTestMatrix(nRep)
% Suggested matrix: carriage 1 with all springs; carriages 2-3 with S2 (+ cross-check).
W = {[], 3, 1, [1 3], [1 2 3]};           % added mass levels
plan = {1,'S1',1:5; 1,'S2',1:5; 1,'S3',1:5; 2,'S2',1:5; 2,'S1',[1 5]; ...
        3,'S2',1:5; 3,'S3',[1 5]};
tl = {};
for q = 1:size(plan,1)
    for w = plan{q,3}
        for rep = 1:nRep
            wn = strrep(num2str(W{w}), ' ', '');  if isempty(wn), wn = '0'; end
            tl(end+1,:) = {sprintf('C%d_%s_w%s_r%d.mat', plan{q,1}, plan{q,2}, wn, rep), ...
                            plan{q,1}, plan{q,2}, W{w}};
        end
    end
end
end

function tl = testLogFromFolder(folder)
% Test log from file names C<car>_<spring>_w<weights>_r<rep>.mat
F = dir(fullfile(folder, '*.mat'));  tl = cell(0, 4);
for q = 1:numel(F)
    tk = regexp(F(q).name, '^C(\d)_(\w+?)_w(\d+)_r\d+\.mat$', 'tokens', 'once');
    if isempty(tk), fprintf('  skipped (name not recognised): %s\n', F(q).name); continue; end
    w = tk{3} - '0';  w = w(w > 0);
    tl(end+1,:) = {F(q).name, str2double(tk{1}), tk{2}, w};
end
if isempty(tl), error('No test files found in %s', folder); end
end

function d = simulateFreeDecay(p, Ts, Tend, X0, cpm)
% Synthetic recording: 1 s hold at X0, release, sampling Ts, encoder quantisation.
f = @(t,z) [z(2); (-p.k*z(1) - p.c*z(2) - p.Fc*tanh(z(2)/1e-3))/p.m];
tr = (0:Ts:Tend-1)';
[~, z] = ode45(f, tr, [X0; 0], odeset('RelTol',1e-8,'AbsTol',1e-11));
th = (0:Ts:1-Ts)';
d.t = [th; 1 + tr];
d.x = round(cpm*[X0 + 2e-5*randn(size(th)); z(:,1)]);
end
