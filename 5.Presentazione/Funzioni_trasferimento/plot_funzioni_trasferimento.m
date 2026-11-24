%% plot_funzioni_trasferimento - Bode plots of the closed-loop (controlled) systems
% LAB Mechatronics - Linear Masses - plots for the final presentation.
%
% For each controller of ../common/lm_controllers.m the discrete closed loop (Ts = 0.01 s) is
% rebuilt exactly as it runs on the board, with the gains of the same lab test used for the u plots:
%   - plant: identified linear model of the bench (c2d, ZOH); for LQG the Ad, Bd saved in the test file;
%   - PID: discrete PID block (trapezoidal integrator and derivative filter) on the error r - x1;
%   - pole placement / LQR: u = K_ff*r + xi - K_vel*v_hat - K_pos*x, v_hat = backward difference of
%     the encoder (Discrete Derivative), xi = forward-Euler integral of K_i*(r - x_tracked);
%   - LQG: same, with the states estimated by the discrete Kalman filter (A_kbf_d, B_kbf_d) fed by
%     the saturated u and the encoders (and K_dist*f_hat for the disturbance-estimation version).
% Input: position reference r. Outputs: positions x1..xn and command u. Saturation, Coulomb
% friction and encoder quantization are not in the linear model.
% LQG + trajectory: the plot shows its FEEDBACK loop only (reference through the integrator and a
% static K_ff = 1/dcgain); with the ideal trajectory feed-forward x_tracked/r = 1. The bench and
% VM gain/phase measured on the sine segments of the trajectory test are added as markers.
% Pole placement 2 carriages: the gain/phase measured at the bench with the sine tests
% (PP2_sin*.mat, same gains) are added as markers.
%
% Output (folder figures/): one Bode figure per controller, collocated vs non-collocated
% comparisons, overviews for 1, 2 and 3 carriages, r -> u overview, table tf_summary.csv
% (bandwidth, resonance peak, stability). Each figure as .png (300 dpi) and .pdf (vector).
%
% HOW TO USE: run this script (F5). No workspace variables are needed. Settings below.

clear; close all; clc

%% Settings
showIds      = {};            % {} = all, or e.g. {'LQG_3C_col', 'LQG_3C_nc'}
includeDelay = false;         % true: add the one-sample computation delay of the board on u
fRange       = [0.05 45];     % [Hz] frequency axis (Nyquist = 50 Hz for Ts = 0.01 s)
nFreq        = 800;
saveFigures  = true;
formats      = {'png', 'pdf'};
fontSize     = 13;

%% Paths
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(fileparts(here), 'common'));
P = lm_paths();
outDir = fullfile(here, 'figures');
if saveFigures && ~isfolder(outDir), mkdir(outDir); end
C = lm_controllers();
if ~isempty(showIds), C = C(ismember({C.id}, showIds)); end

Ts = 0.01;
f  = logspace(log10(fRange(1)), log10(fRange(2)), nFreq);
w  = 2*pi*f;
cCar = {[0 0.35 0.85], [0 0.6 0.25], [0.55 0.2 0.7]};      % carriage 1, 2, 3
cCol = [0 0.35 0.85];  cNc = [0.85 0.2 0.1];

%% 1) Closed loops
R = struct('c', {}, 'T', {}, 'sys', {}, 'mag', {}, 'ph', {}, 'magU', {}, 'info', {});
for i = 1:numel(C)
    c = C(i);
    fprintf('[%d/%d] %s (%s)\n', i, numel(C), c.label, c.data);
    T = lm_load_test(c);
    sys = closed_loop(T, c.nCarts, Ts, includeDelay);
    [mg, ph] = bode(sys, w);
    mag = squeeze(mg(1:c.nCarts, 1, :));  phs = squeeze(ph(1:c.nCarts, 1, :));
    if c.nCarts == 1, mag = mag(:).';  phs = phs(:).'; end
    phs = unwrap_deg(phs);
    magU = squeeze(mg(end, 1, :)).';
    info = tf_info(sys, T.tracked, Ts);
    fprintf('   stable %d | DC x%d/r = %.3f | bandwidth (-3 dB) %.2f Hz | peak %.1f dB at %.2f Hz | max|u/r| %.1f\n', ...
            info.stable, T.tracked, info.dc, info.bw, info.peakdB, info.fpeak, max(magU));
    R(end+1) = struct('c', c, 'T', T, 'sys', sys, 'mag', mag, 'ph', phs, 'magU', magU, 'info', info); %#ok<SAGROW>
end

%% 2) One Bode figure per controller (all the carriages, tracked one in bold)
for i = 1:numel(R)
    c = R(i).c;  T = R(i).T;
    fg = figure('Name', ['Bode - ' c.label], 'Color', 'w', 'Position', [100 100 900 700]);
    tl = tiledlayout(fg, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    a1 = nexttile(tl);  a2 = nexttile(tl);
    hold([a1 a2], 'on');  lg = {};
    for j = 1:c.nCarts
        lw = 1.2 + 1.0*(j == T.tracked);
        semilogx(a1, f, 20*log10(R(i).mag(j, :)), 'Color', cCar{j}, 'LineWidth', lw);
        semilogx(a2, f, R(i).ph(j, :), 'Color', cCar{j}, 'LineWidth', lw);
        s = sprintf('x_%d / r', j);  if j == T.tracked, s = [s ' (tracked)']; end %#ok<AGROW>
        lg{end+1} = s; %#ok<SAGROW>
    end
    [lg] = add_measured(a1, a2, c, T, lg);
    yline(a1, -3, 'k:', 'HandleVisibility', 'off');
    style_bode(a1, a2, fRange, fontSize);
    legend(a1, lg, 'Location', 'southwest');
    ttl = c.label;
    if strcmp(c.arch, 'lqg') && isfield(T.G, 'feedforward'), ttl = [ttl ' (feedback loop)']; end
    title(a1, ttl, 'FontWeight', 'bold');
    subtitle(a1, sprintf('Closed loop r \\rightarrow x  |  gains of test %s  |  bandwidth %.2f Hz%s', ...
             strrep(T.name, '_', '\_'), R(i).info.bw, peak_str(R(i).info)));
    save_fig(fg, outDir, ['bode_' c.id], saveFigures, formats);
end

%% 3) Collocated vs non-collocated (same controller): r -> x_tracked and r -> u
keys = unique(arrayfun(@(r) string(r.c.pair), R), 'stable');
keys = keys(keys ~= "");
for k = 1:numel(keys)
    idx = find(arrayfun(@(r) string(r.c.pair) == keys(k), R));
    if numel(idx) < 2, continue; end
    fg = figure('Name', ['Col vs non-col - ' char(keys(k))], 'Color', 'w', 'Position', [100 100 1300 700]);
    tl = tiledlayout(fg, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    a1 = nexttile(tl, 1);  a2 = nexttile(tl, 3);  a3 = nexttile(tl, 2, [2 1]);
    hold([a1 a2 a3], 'on');  lg = {};
    for q = idx
        r = R(q);  j = r.T.tracked;
        if strcmp(r.c.conf, 'col'), cc = cCol; nm = 'collocated'; else, cc = cNc; nm = 'non-collocated'; end
        semilogx(a1, f, 20*log10(r.mag(j, :)), 'Color', cc, 'LineWidth', 2);
        semilogx(a2, f, r.ph(j, :), 'Color', cc, 'LineWidth', 2);
        semilogx(a3, f, 20*log10(r.magU), 'Color', cc, 'LineWidth', 2);
        lg{end+1} = sprintf('%s: x_%d / r  (BW %.2f Hz)', nm, j, r.info.bw); %#ok<SAGROW>
    end
    yline(a1, -3, 'k:', 'HandleVisibility', 'off');
    style_bode(a1, a2, fRange, fontSize);
    legend(a1, lg, 'Location', 'southwest');
    base = strtrim(regexprep(R(idx(1)).c.label, ',?\s*(non-)?collocated', ''));
    title(a1, [base ': r \rightarrow tracked carriage'], 'FontWeight', 'bold');
    set(a3, 'XScale', 'log', 'FontSize', fontSize);  grid(a3, 'on');  box(a3, 'on');
    xlim(a3, fRange);  xlabel(a3, 'Frequency [Hz]');  ylabel(a3, '|u / r|  [dB, 1/m]');
    title(a3, 'Command: r \rightarrow u', 'FontWeight', 'bold');
    legend(a3, arrayfun(@(r) conf_name(r.c.conf), R(idx), 'UniformOutput', false), 'Location', 'northwest');
    save_fig(fg, outDir, ['bode_col_vs_nc_' char(keys(k))], saveFigures, formats);
end

%% 4) Overviews: r -> x_tracked of all the controllers with 1, 2, 3 carriages
pal = lines(8);
for n = 1:3
    idx = find(arrayfun(@(r) r.c.nCarts == n, R));
    if isempty(idx), continue; end
    fg = figure('Name', sprintf('Bode overview - %d carriage(s)', n), 'Color', 'w', 'Position', [100 100 1000 750]);
    tl = tiledlayout(fg, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    a1 = nexttile(tl);  a2 = nexttile(tl);  hold([a1 a2], 'on');  lg = {};
    for q = 1:numel(idx)
        r = R(idx(q));  j = r.T.tracked;
        ls = '-';  if strcmp(r.c.conf, 'nc'), ls = '--'; end
        semilogx(a1, f, 20*log10(r.mag(j, :)), ls, 'Color', pal(q, :), 'LineWidth', 1.8);
        semilogx(a2, f, r.ph(j, :), ls, 'Color', pal(q, :), 'LineWidth', 1.8);
        lg{end+1} = sprintf('%s (x_%d)', r.c.label, j); %#ok<SAGROW>
    end
    yline(a1, -3, 'k:', 'HandleVisibility', 'off');
    style_bode(a1, a2, fRange, fontSize);
    legend(a1, lg, 'Location', 'southwest', 'FontSize', fontSize - 3);
    if n == 1, s = ''; else, s = 's'; end
    title(a1, sprintf('Closed loop r \\rightarrow tracked carriage - %d carriage%s', n, s), 'FontWeight', 'bold');
    subtitle(a1, 'solid: collocated, dashed: non-collocated');
    save_fig(fg, outDir, sprintf('bode_overview_%dC', n), saveFigures, formats);
end

%% 5) Overview r -> u of all the controllers
fg = figure('Name', 'r -> u overview', 'Color', 'w', 'Position', [100 100 1000 600]);
ax = axes(fg);  hold(ax, 'on');  pal = lines(numel(R));  lg = {};
for q = 1:numel(R)
    ls = '-';  if strcmp(R(q).c.conf, 'nc'), ls = '--'; end
    semilogx(ax, f, 20*log10(R(q).magU), ls, 'Color', pal(q, :), 'LineWidth', 1.6);
    lg{end+1} = R(q).c.label; %#ok<SAGROW>
end
set(ax, 'XScale', 'log', 'FontSize', fontSize);  grid(ax, 'on');  box(ax, 'on');  xlim(ax, fRange);
xlabel(ax, 'Frequency [Hz]');  ylabel(ax, '|u / r|  [dB, 1/m]');
title(ax, 'Control effort: closed loop r \rightarrow u', 'FontWeight', 'bold');
subtitle(ax, 'solid: collocated, dashed: non-collocated');
legend(ax, lg, 'Location', 'northwest', 'FontSize', fontSize - 4);
save_fig(fg, outDir, 'bode_u_overview', saveFigures, formats);

%% 6) Summary table
Tm = table(arrayfun(@(r) string(r.c.id), R)', arrayfun(@(r) string(r.T.name), R)', ...
           arrayfun(@(r) r.T.tracked, R)', arrayfun(@(r) r.info.stable, R)', arrayfun(@(r) r.info.dc, R)', ...
           arrayfun(@(r) r.info.bw, R)', arrayfun(@(r) r.info.peakdB, R)', arrayfun(@(r) r.info.fpeak, R)', ...
           arrayfun(@(r) r.info.maxPole, R)', ...
           'VariableNames', {'Controller', 'Test', 'Tracked', 'Stable', 'DCgain', 'Bandwidth_Hz', ...
                             'Peak_dB', 'PeakFreq_Hz', 'MaxPoleModulus'});
disp(Tm);
if saveFigures, writetable(Tm, fullfile(outDir, 'tf_summary.csv')); end
fprintf('\nFigures saved in %s\n', outDir);

%% ================================================================================================
function sys = closed_loop(T, n, Ts, includeDelay)
% Discrete closed loop, input r, outputs [x1 .. xn, u].
G = T.G;  itr = T.tracked;
if isfield(G, 'Ad')
    Ad = G.Ad;  Bd = G.Bd;
else
    [A, B] = lm_plant(n);
    s = c2d(ss(A, B, eye(2*n), 0), Ts, 'zoh');  Ad = s.A;  Bd = s.B;
end
ns = 2*n;  Cy = [zeros(n), eye(n)];  etr = zeros(1, n);  etr(itr) = 1;
% Plant (optionally with one sample of delay on u)
if includeDelay
    Ap = [Ad, Bd; zeros(1, ns+1)];  Bp = [zeros(ns, 1); 1];  Cp = [Cy, zeros(n, 1)];
else
    Ap = Ad;  Bp = Bd;  Cp = Cy;
end
% Controller: xc+ = Ac xc + Bcr r + Bcy y,  u = Cc xc + Dcr r + Dcy y
switch G.arch
    case 'pid'
        K = ss(pid(G.P, G.I, G.D, 1/G.N, Ts, 'IFormula', fmt(G.IFormula), 'DFormula', fmt(G.DFormula)));
        Ac = K.A;  Cc = K.C;
        Bcr = K.B;  Bcy = -K.B*etr;  Dcr = K.D;  Dcy = -K.D*etr;
    case 'sf'                                   % xc = [y_prev (n); xi]
        Ac  = [zeros(n), zeros(n, 1); zeros(1, n), 1];
        Bcy = [eye(n); -Ts*G.Ki*etr];  Bcr = [zeros(n, 1); Ts*G.Ki];
        Cc  = [G.Kv/Ts, 1];  Dcr = G.Kff;  Dcy = -(G.Kv/Ts + G.Kp);
    case 'lqg'                                  % xc = [xh (nf); xi; (u_prev)]
        nf = size(G.Akf, 1);
        Kx = [-G.Kpp(:).', zeros(1, nf - ns)];
        if ~isempty(G.Kd) && nf > ns, Kx(ns+1:end) = G.Kd(:).'; end
        Lu  = Kx*G.Ckf;                         % u = Kff r + xi + Lu xh
        Bku = G.Bkf(:, 1);  Bky = G.Bkf(:, 2:end);
        Cc0 = [Lu, 1];
        if G.kbfDelay
            Ac  = [G.Akf, zeros(nf, 1), Bku; zeros(1, nf), 1, 0; Cc0, 0];
            Bcr = [zeros(nf, 1); Ts*G.Ki; G.Kff];
            Bcy = [Bky; -Ts*G.Ki*etr; zeros(1, n)];
            Cc  = [Cc0, 0];
        else
            Ac  = [G.Akf + Bku*Lu, Bku; zeros(1, nf), 1];
            Bcr = [Bku*G.Kff; Ts*G.Ki];
            Bcy = [Bky; -Ts*G.Ki*etr];
            Cc  = Cc0;
        end
        Dcr = G.Kff;  Dcy = zeros(1, n);
end
% Interconnection
Acl = [Ap + Bp*Dcy*Cp, Bp*Cc;  Bcy*Cp, Ac];
Bcl = [Bp*Dcr; Bcr];
Ccl = [Cp, zeros(n, size(Ac, 1));  Dcy*Cp, Cc];
Dcl = [zeros(n, 1); Dcr];
sys = ss(Acl, Bcl, Ccl, Dcl, Ts);
sys.InputName = 'r';
sys.OutputName = [arrayfun(@(j) sprintf('x%d', j), 1:n, 'UniformOutput', false), {'u'}];
end

function s = fmt(m)
% Simulink PID block method names -> pid() formula names
switch lower(strrep(m, ' ', ''))
    case 'trapezoidal',    s = 'Trapezoidal';
    case 'forwardeuler',   s = 'ForwardEuler';
    case 'backwardeuler',  s = 'BackwardEuler';
    otherwise,             s = 'ForwardEuler';
end
end

function info = tf_info(sys, itr, Ts)
p = pole(sys);
info.maxPole = max(abs(p));
info.stable  = info.maxPole < 1;
Ttr = sys(itr, 1);
info.dc = dcgain(Ttr);
wg = logspace(-2, log10(pi/Ts) - 1e-6, 4000);
m  = squeeze(abs(freqresp(Ttr, wg)));
[pk, ip] = max(m);
info.peakdB = 20*log10(pk);  info.fpeak = wg(ip)/(2*pi);
k = find(20*log10(m) < 20*log10(abs(info.dc)) - 3, 1, 'first');
if isempty(k), info.bw = NaN; else, info.bw = wg(k)/(2*pi); end
end

function ph = unwrap_deg(ph)
ph = rad2deg(unwrap(deg2rad(ph), [], 2));
for j = 1:size(ph, 1)                   % start the phase close to 0 deg at low frequency
    ph(j, :) = ph(j, :) - 360*round(ph(j, 1)/360);
end
end

function style_bode(a1, a2, fRange, fs)
set([a1 a2], 'XScale', 'log', 'FontSize', fs);
grid(a1, 'on');  grid(a2, 'on');  box(a1, 'on');  box(a2, 'on');
xlim(a1, fRange);  xlim(a2, fRange);
ylabel(a1, 'Magnitude [dB]');  ylabel(a2, 'Phase [deg]');  xlabel(a2, 'Frequency [Hz]');
linkaxes([a1 a2], 'x');
end

function lg = add_measured(a1, a2, c, T, lg)
% Bench / VM gain and phase measured with sinusoidal references, where available.
P = lm_paths();
switch c.id
    case 'PP_2C'                         % sine tests with the same gains
        fl = dir(fullfile(P.controllers, '2 carrelli', 'Pole Placement', 'Prove_laboratorio', 'PP2_sin*.mat'));
        F = [];  M = [];  Ph = [];
        for k = 1:numel(fl)
            s = load(fullfile(fl(k).folder, fl(k).name));
            Ks = s.prova.K_aug;  if ischar(Ks) || isstring(Ks), Ks = str2num(Ks); end %#ok<ST2NM>
            if max(abs(Ks(:).' - [T.G.Kv, T.G.Kp, -T.G.Ki])) > 1e-3, continue; end   % same gains only
            g = s.prova.sine_gain_phase;
            F(end+1) = s.prova.sine.w/(2*pi); %#ok<AGROW>
            M(end+1) = g.m1;  Ph(end+1) = g.p1; %#ok<AGROW>
        end
        if ~isempty(F)
            semilogx(a1, F, 20*log10(M), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7);
            semilogx(a2, F, Ph, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7, 'HandleVisibility', 'off');
            lg = [lg, {'x_1/r measured at the bench (sine tests)'}];
        end
    case {'TRAJ_2C_col', 'TRAJ_2C_nc'}   % sine segments of the trajectory test (with feed-forward)
        s = load(fullfile(P.controllers, c.data));
        S = s.summary;
        if istable(S) && any(strcmp(S.Properties.VariableNames, 'Gain_bench'))
            sel = S.Type == "sine";
            fq = cellfun(@(t) sscanf(regexp(char(t), '[\d\.]+(?= Hz)', 'match', 'once'), '%f'), cellstr(S.Segment(sel)));
            semilogx(a1, fq, 20*log10(S.Gain_bench(sel)), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7);
            semilogx(a2, fq, S.Phase_bench_deg(sel), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7, 'HandleVisibility', 'off');
            semilogx(a1, fq, 20*log10(S.Gain_VM(sel)), 's', 'Color', [0.9 0.35 0], 'LineWidth', 1.5, 'MarkerSize', 8);
            semilogx(a2, fq, S.Phase_VM_deg(sel), 's', 'Color', [0.9 0.35 0], 'LineWidth', 1.5, 'MarkerSize', 8, 'HandleVisibility', 'off');
            lg = [lg, {sprintf('x_%d/r bench, with feed-forward (sine segments)', T.tracked), ...
                       sprintf('x_%d/r virtual model, with feed-forward', T.tracked)}];
        end
end
end

function save_fig(fg, outDir, name, doSave, formats)
if ~doSave, return; end
for k = 1:numel(formats)
    fn = fullfile(outDir, [name '.' formats{k}]);
    if strcmpi(formats{k}, 'pdf')
        exportgraphics(fg, fn, 'ContentType', 'vector');
    else
        exportgraphics(fg, fn, 'Resolution', 300);
    end
end
end

function s = conf_name(conf)
if strcmp(conf, 'col'), s = 'collocated'; else, s = 'non-collocated'; end
end

function s = peak_str(info)
if info.peakdB > 0.05, s = sprintf(', resonance peak %+.1f dB at %.2f Hz', info.peakdB, info.fpeak); else, s = ''; end
end
