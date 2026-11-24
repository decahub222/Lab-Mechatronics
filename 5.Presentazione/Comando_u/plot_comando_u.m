%% plot_comando_u - control command u: lab bench vs Simulink virtual model, for every controller
% LAB Mechatronics - Linear Masses - plots for the final presentation.
%
% For each controller listed in ../common/lm_controllers.m (one representative lab test each):
%   - u recorded at the bench (To Workspace u_log of the *_Real model);
%   - u of the Simulink virtual model (VM) with the same gains, reference and duration:
%       * read from the .mat when the salva_prova_* script already saved it (dati_vm / vm);
%       * otherwise simulated here (sim_vm.m): pole placement 2 carriages with
%         PolePlacement_2masse_VMrepo, non-collocated LQR with LQR_NonCollocato_VM: both built from the
%         repository bench models by crea_VM.m in a temporary folder outside the repository;
%       * PID and pole placement 1 carriage: no virtual model in the repository, bench u only.
% Output (folder figures/): one figure per controller (u, and the tracked position below it),
% a summary figure with all the controllers, a table with the metrics (u_metrics.csv).
% Each figure is saved as .png (300 dpi) and .pdf (vector, for the slides).
%
% HOW TO USE: run this script (F5). No workspace variables are needed. Settings below.

clear; close all; clc

%% Settings
showIds       = {};          % {} = all the controllers, or e.g. {'LQG_2C_col', 'LQG_2C_nc'}
showPosition  = true;        % second panel with the tracked carriage position
alignOnset    = true;        % shift the bench record when its motion starts later than in the VM
                             % (enable switch turned on after the start); the shift is printed
saveFigures   = true;
formats       = {'png', 'pdf'};
fontSize      = 13;

%% Paths
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(fileparts(here), 'common'));
P = lm_paths();
outDir = fullfile(here, 'figures');
if saveFigures && ~isfolder(outDir), mkdir(outDir); end

C = lm_controllers();
if ~isempty(showIds), C = C(ismember({C.id}, showIds)); end
cB = [0 0.35 0.85];  cV = [0.90 0.35 0];  cR = [0.2 0.2 0.2];

%% 1) Data: bench (from the lab file) and virtual model (saved or simulated)
R = struct('c', {}, 'T', {}, 'shift', {}, 'm', {});
for i = 1:numel(C)
    c = C(i);
    fprintf('\n[%d/%d] %s - %s\n', i, numel(C), c.label, c.data);
    T = lm_load_test(c);
    if isempty(T.vm) && isempty(c.vm)
        fprintf('   no virtual model in the repository for this controller: bench u only\n');
    elseif isempty(T.vm)
        fprintf('   VM u not saved in the file: simulating %s ...\n', c.vm);
        try
            T.vm = sim_vm(c, T, P);
        catch err
            warning('VM simulation of %s failed: %s', c.id, err.message);
        end
    end
    % Motion onset alignment (steps only)
    shift = 0;
    if alignOnset && ~isempty(T.vm) && ~isnan(T.ref)
        tb = onset(T.bench.tx{T.tracked}, T.bench.x{T.tracked}, T.ref);
        tv = onset(T.vm.tx{T.tracked},    T.vm.x{T.tracked},    T.ref);
        if ~isnan(tb) && ~isnan(tv) && tb - tv > 0.05
            shift = tb - tv;
            T.bench.t_u = T.bench.t_u - shift;
            for j = 1:numel(T.bench.tx)
                if ~isempty(T.bench.tx{j}), T.bench.tx{j} = T.bench.tx{j} - shift; end
            end
            fprintf('   bench motion starts %.2f s after the VM: bench record shifted by -%.2f s\n', shift, shift);
        end
    end
    m = metrics(T, c.tWin);
    fprintf('   max|u| bench %.3f, VM %.3f | RMS(u_bench - u_VM) %.4f (window %g-%g s), %.4f (whole record)\n', ...
            m.umaxB, m.umaxV, m.rmsWin, c.tWin(1), c.tWin(2), m.rmsAll);
    R(end+1) = struct('c', c, 'T', T, 'shift', shift, 'm', m); %#ok<SAGROW>
end

%% 2) One figure per controller
for i = 1:numel(R)
    c = R(i).c;  T = R(i).T;  m = R(i).m;
    f = figure('Name', ['u - ' c.label], 'Color', 'w', 'Position', [100 100 900 650]);
    if showPosition, tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    else,            tl = tiledlayout(f, 1, 1, 'Padding', 'compact'); end
    ax = nexttile(tl);
    plot_u(ax, T, c, cB, cV, true);
    title(ax, c.label, 'FontWeight', 'bold');
    if isnan(m.rmsWin), s = 'no virtual model in the repository';
    else, s = sprintf('RMS(u_{bench} - u_{VM}) = %.3f', m.rmsWin); end
    subtitle(ax, sprintf('Test %s  |  %s', strrep(T.name, '_', '\_'), s));
    set(ax, 'FontSize', fontSize);
    if showPosition
        ax2 = nexttile(tl);  hold(ax2, 'on');  grid(ax2, 'on');  box(ax2, 'on');
        j = T.tracked;
        plot(ax2, T.refSig.t, T.refSig.r*1e3, '--', 'Color', cR, 'LineWidth', 1.0);
        plot(ax2, T.bench.tx{j}, T.bench.x{j}*1e3, '-', 'Color', cB, 'LineWidth', 1.6);
        lg = {'reference', 'bench'};
        if ~isempty(T.vm) && ~isempty(T.vm.x{j})
            plot(ax2, T.vm.tx{j}, T.vm.x{j}*1e3, '--', 'Color', cV, 'LineWidth', 1.6);
            lg{end+1} = 'virtual model'; %#ok<SAGROW>
        end
        xlim(ax2, c.tWin);  xlabel(ax2, 'Time [s]');  ylabel(ax2, sprintf('x_%d [mm]', j));
        legend(ax2, lg, 'Location', 'best');
        title(ax2, sprintf('Tracked carriage %d', j), 'FontWeight', 'normal');
        set(ax2, 'FontSize', fontSize);
        linkaxes([ax ax2], 'x');
    end
    save_fig(f, outDir, ['u_' c.id], saveFigures, formats);
end

%% 3) Summary figure: u of all the controllers
nR = numel(R);
if nR > 1
    nc = min(3, nR);  nr = ceil(nR/nc);
    f = figure('Name', 'u - all controllers', 'Color', 'w', 'Position', [50 50 1500 300*nr]);
    tl = tiledlayout(f, nr, nc, 'TileSpacing', 'compact', 'Padding', 'compact');
    for i = 1:nR
        ax = nexttile(tl);
        plot_u(ax, R(i).T, R(i).c, cB, cV, i == 1);
        title(ax, R(i).c.label, 'FontSize', 10, 'FontWeight', 'bold');
        if isnan(R(i).m.rmsWin), s = 'bench only (no VM in the repository)';
        else, s = sprintf('RMS diff. %.3f', R(i).m.rmsWin); end
        subtitle(ax, s, 'FontSize', 9);
        set(ax, 'FontSize', 9);
    end
    title(tl, 'Control command u: bench (solid) vs Simulink virtual model (dashed)', 'FontSize', 14);
    save_fig(f, outDir, 'u_all_controllers', saveFigures, formats);
end

%% 4) Metrics table
ids = arrayfun(@(r) string(r.c.id), R)';  tests = arrayfun(@(r) string(r.T.name), R)';
mB = arrayfun(@(r) r.m.umaxB, R)';  mV = arrayfun(@(r) r.m.umaxV, R)';
rW = arrayfun(@(r) r.m.rmsWin, R)';  rA = arrayfun(@(r) r.m.rmsAll, R)';  sh = [R.shift]';
Tm = table(ids, tests, mB, mV, rW, rA, sh, 'VariableNames', ...
           {'Controller', 'Test', 'uMax_bench', 'uMax_VM', 'RMS_diff_window', 'RMS_diff_record', 'BenchShift_s'});
disp(Tm);
if saveFigures, writetable(Tm, fullfile(outDir, 'u_metrics.csv')); end
fprintf('\nFigures saved in %s\n', outDir);

%% ================================================================================================
function plot_u(ax, T, c, cB, cV, withLegend)
hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
stairs(ax, T.bench.t_u, T.bench.u, '-', 'Color', cB, 'LineWidth', 1.4);
lg = {'bench (measured)'};
if ~isempty(T.vm)
    stairs(ax, T.vm.t_u, T.vm.u, '--', 'Color', cV, 'LineWidth', 1.4);
    lg{end+1} = 'virtual model (Simulink)';
end
sel = T.bench.t_u >= c.tWin(1) & T.bench.t_u <= c.tWin(2);
uMax = max(abs(T.bench.u(sel)));
if ~isempty(T.vm), uMax = max(uMax, max(abs(T.vm.u(T.vm.t_u >= c.tWin(1) & T.vm.t_u <= c.tWin(2))))); end
if uMax > 0.8*T.usat
    yline(ax, T.usat*[-1 1], 'r:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
end
xlim(ax, c.tWin);
xlabel(ax, 'Time [s]');  ylabel(ax, 'u [-]  (V_{motor} = 24 V \cdot u)');
if withLegend, legend(ax, lg, 'Location', 'best'); end
end

function m = metrics(T, win)
m.umaxB = max(abs(T.bench.u(T.bench.t_u >= win(1) & T.bench.t_u <= win(2))));
m.umaxV = NaN;  m.rmsWin = NaN;  m.rmsAll = NaN;
if isempty(T.vm), return; end
m.umaxV = max(abs(T.vm.u(T.vm.t_u >= win(1) & T.vm.t_u <= win(2))));
[tv, iu] = unique(T.vm.t_u);  uv = T.vm.u(iu);
tb = T.bench.t_u;  ub = T.bench.u;
ok = tb >= tv(1) & tb <= tv(end);
d  = ub(ok) - interp1(tv, uv, tb(ok), 'previous');
tt = tb(ok);
m.rmsAll = sqrt(mean(d.^2));
w = tt >= win(1) & tt <= win(2);
m.rmsWin = sqrt(mean(d(w).^2));
end

function t0 = onset(t, x, r)
t0 = NaN;
if isempty(x) || isnan(r) || r == 0, return; end
k = find(abs(x) > 0.02*abs(r), 1, 'first');
if ~isempty(k), t0 = t(k); end
end

function save_fig(f, outDir, name, doSave, formats)
if ~doSave, return; end
for k = 1:numel(formats)
    fn = fullfile(outDir, [name '.' formats{k}]);
    if strcmpi(formats{k}, 'pdf')
        exportgraphics(f, fn, 'ContentType', 'vector');
    else
        exportgraphics(f, fn, 'Resolution', 300);
    end
end
end
