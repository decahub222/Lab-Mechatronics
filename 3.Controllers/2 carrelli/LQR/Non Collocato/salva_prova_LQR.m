%% salva_prova_LQR - log of an LQR bench test + comparison with the virtual bench (VM)
% LAB Mechatronics - Linear Masses - LQR collocated, no Kalman filter.
% STEP tests only (Constant or Step reference). For sine tests use salva_prova_seno_LQR.m.
%
% HOW TO USE (new test)
%   1. Run the design script (LQR_CollocatoNOKalman.m): it puts K_pp, K_i, Gp1, ... in the workspace.
%   2. Run the test at the bench with LQR_CollocatoNOKalman_Real, then press STOP
%      (the To Workspace data arrive at Stop).
%   3. Run this script. It:
%      a) reads the bench data (x1_log, x2_log, u_log) from "out" or from the workspace;
%      b) simulates the virtual bench LQR_Collocato_NoKalmanVM with the SAME gains, reference and
%         duration as the test;
%      c) computes OS, settling time, steady-state error, max |u| for bench and VM, and the RMS
%         difference bench - VM;
%      d) shows the plots in separate windows (x1, x2, u, whole record) and saves everything in
%         Prove_laboratorio: <tag>_rNN_<date>.mat, one .png per plot (_x1, _x2, _u, _full) and one
%         row in registro_prove_LQR.xlsx.
%   Do not change the design script or the models between the test and this script.
%
% RE-PROCESS AN OLD TEST
%   Set slReload to the .mat file of a test saved earlier (also by the old salva_prova.m,
%   e.g. 'PP1_r01_2026-10-29.mat'): the bench data and the gains K_aug are taken from the file,
%   the VM is simulated with those gains and the comparison plot is redrawn (nothing is overwritten,
%   new files <old name>_vsVM_x1.png, _x2, _u, _full are saved). The design script must have been run (Gp1 is needed).

%% Settings
slReload  = '';                                  % '' = new test; or name of a .mat in Prove_laboratorio
slRealMdl = 'LQR_CollocatoNOKalman_Real';        % bench model
slVMMdl   = 'LQR_Collocato_NoKalmanVM';          % virtual bench model
slNames   = struct('x1', 'x1_log', 'x2', 'x2_log', 'u', 'u_log');   % To Workspace names
slSpec    = struct('OS', 10, 'ts', 0.5, 'ess', 0.1e-3, 'uMax', 0.5); % group specifications
slBand    = 0.02;                                % settling band for ts (0.02 = 2 %, 0.05 = 5 %)
slTplot   = 10;                                   % [s] window shown in the zoomed plots
slXstop   = 0.029;                               % [m] close to the travel stops (check)
slTag     = 'LQRcol_NoKF';                       % prefix of the saved files

%% 0) Folders
slDir = fileparts(mfilename('fullpath'));
if isempty(slDir), slDir = pwd; end
slOutDir = fullfile(slDir, 'Prove_laboratorio');
if ~isfolder(slOutDir), mkdir(slOutDir); end
slReg = fullfile(slOutDir, 'registro_prove_LQR.xlsx');

%% 1) Bench data
slOut = [];  slSrc = '';  slOld = [];
if ~isempty(slReload)
    slFileOld = slReload;
    if ~isfile(slFileOld), slFileOld = fullfile(slOutDir, slReload); end
    slOld = load(slFileOld);
    slT1 = slOld.dati.t_x1;  slX1 = slOld.dati.x1;
    slT2 = slOld.dati.t_x2;  slX2 = slOld.dati.x2;
    slTu = slOld.dati.t_u;   slU  = slOld.dati.u;
    slSrc = ['file ' slReload];
else
    if exist('out', 'var') && isa(out, 'Simulink.SimulationOutput')
        if ~any(strcmp(out.who, slNames.x1))
            error('"out" does not contain "%s". Variables in out: %s', slNames.x1, strjoin(out.who, ', '));
        end
        slOut = out;  slSrc = 'out';
        slVars = slOut.who;  slTout = [];
        try, slTout = slOut.tout; catch, end
        slRaw = struct();
        for slF = fieldnames(slNames)'
            slNm = slNames.(slF{1});
            if any(strcmp(slVars, slNm)), slRaw.(slF{1}) = slOut.get(slNm); else, slRaw.(slF{1}) = []; end
        end
        try
            slMdlOut = slOut.SimulationMetadata.ModelInfo.ModelName;
            if ~strcmp(slMdlOut, slRealMdl)
                warning('"out" comes from model %s, not from the bench model %s.', slMdlOut, slRealMdl);
            end
        catch
        end
    else
        slSrc = 'workspace variables';  slTout = [];
        if exist('tout', 'var'), slTout = tout; end
        slRaw = struct();
        for slF = fieldnames(slNames)'
            slNm = slNames.(slF{1});
            if exist(slNm, 'var'), slRaw.(slF{1}) = eval(slNm); else, slRaw.(slF{1}) = []; end
        end
    end
    [slT1, slX1] = sl_get(slRaw.x1, slTout);
    [slT2, slX2] = sl_get(slRaw.x2, slTout);
    [slTu, slU]  = sl_get(slRaw.u,  slTout);
end
if isempty(slX1) || isempty(slU)
    error(['Bench data not found (%s, %s). Press Stop at the bench first, and check the ' ...
           'Variable name of the To Workspace blocks (slNames).'], slNames.x1, slNames.u);
end
slHasX2 = ~isempty(slX2);
fprintf('Bench data read from: %s (%.1f s of record)\n', slSrc, slT1(end));

%% 2) Parameters of the test (from the bench model)
slRef = NaN;  slUsat = NaN;  slILim = NaN;
if ~bdIsLoaded(slRealMdl), load_system(fullfile(slDir, [slRealMdl '.slx'])); end
if isempty(slReload) && sl_sine_on(slRealMdl)
    error('The Sine Wave is connected in %s: this is a sine test, use salva_prova_seno_LQR.m.', slRealMdl);
end
try
    [slRef, slUsat, slILim] = sl_params(slRealMdl);
catch slErr
    warning('Parameters not read from %s (%s).', slRealMdl, slErr.message);
end
if isnan(slRef)
    slRef = round(mean(slX1(slT1 >= slT1(end) - 0.5))*1e3)/1e3;
    warning('Reference not found in the model: assumed %.1f mm.', slRef*1e3);
end
if isnan(slUsat), slUsat = 0.5; end

% Gains used in the test
slKbak = {};                                     % to restore the workspace after a reload
if ~isempty(slOld)
    slKaug = eval(slOld.prova.K_aug);            % saved as a string by mat2str
    if exist('K_pp', 'var'), slKbak = {K_pp, K_i}; end
    K_pp = slKaug(1:4);  K_i = -slKaug(5);       % the VM model reads K_pp and K_i
elseif exist('K_aug', 'var')
    slKaug = K_aug;
else
    slKaug = [K_pp(:).', -K_i];
end
slKstr = mat2str(round(slKaug, 4));
fprintf('Gains: K_aug = %s, reference %.1f mm, u_sat = %.2f\n', slKstr, slRef*1e3, slUsat);

% Motion onset (if the enable switch was turned on after the start, the bench lags the VM)
slTon = slT1(find(abs(slX1) > 0.02*abs(slRef), 1, 'first'));
if isempty(slTon), slTon = NaN; end
if slTon > 0.1
    warning(['x1 starts moving only at t = %.2f s: probably the enable switch was turned on after ' ...
             'the start. The VM starts at t = 0, so the curves are shifted (and the integrator at the ' ...
             'bench may have wound up meanwhile).'], slTon);
end

%% 3) Virtual bench simulation (same gains, reference and duration)
if ~bdIsLoaded(slVMMdl), load_system(fullfile(slDir, [slVMMdl '.slx'])); end
try
    [slRefVM, slUsatVM, slILimVM] = sl_params(slVMMdl);
    if abs(slRefVM - slRef) > 1e-9 || abs(slUsatVM - slUsat) > 1e-9 || ...
            ~isequal(slILimVM, slILim)
        warning(['Bench and VM models differ: reference %.1f / %.1f mm, u_sat %.2f / %.2f, ' ...
                 'integrator limit %.2f / %.2f. Align the two models.'], ...
                slRef*1e3, slRefVM*1e3, slUsat, slUsatVM, slILim, slILimVM);
    end
catch
end
slTend = slT1(end);
fprintf('Simulating %s for %.1f s...\n', slVMMdl, slTend);
slVM = sim(slVMMdl, 'StopTime', num2str(slTend, '%.4f'), 'ReturnWorkspaceOutputs', 'on');
slTv = [];  try, slTv = slVM.tout; catch, end
[slTv1, slXv1] = sl_get(slVM.get(slNames.x1), slTv);
[slTv2, slXv2] = sl_get(slVM.get(slNames.x2), slTv);
[slTvu, slUv]  = sl_get(slVM.get(slNames.u),  slTv);
if numel(slKbak) == 2, K_pp = slKbak{1};  K_i = slKbak{2}; end   % restore the design gains

%% 4) Results
slM1  = sl_metrics(slT1,  slX1,  slRef, slBand);
slMv1 = sl_metrics(slTv1, slXv1, slRef, slBand);
slM2  = sl_metrics(slT2,  slX2,  slRef, slBand);
slMv2 = sl_metrics(slTv2, slXv2, slRef, slBand);
slUmax  = max(abs(slU));   slUmaxV = max(abs(slUv));
slNsat  = sum(abs(slU) >= slUsat - 1e-6);
slRms1  = sl_rms(slT1, slX1, slTv1, slXv1);      % [m] RMS of bench - VM
slRms2  = sl_rms(slT2, slX2, slTv2, slXv2);
slChk = sprintf('OS %s | ts %s | ess %s | u %s', ...
                sl_okno(slM1.OS <= slSpec.OS), sl_okno(slM1.ts <= slSpec.ts), ...
                sl_okno(abs(slM1.ess) <= slSpec.ess), sl_okno(slUmax < slSpec.uMax));
slStop = max(abs(slX1)) > slXstop || (slHasX2 && max(abs(slX2)) > slXstop);

fprintf('\n                 OS [%%]   ts%.0f%% [s]   ess [mm]   max|u|\n', slBand*100);
fprintf('x1 bench      %8.1f %10.2f %10.3f %8.3f\n', slM1.OS,  slM1.ts,  slM1.ess*1e3,  slUmax);
fprintf('x1 VM         %8.1f %10.2f %10.3f %8.3f\n', slMv1.OS, slMv1.ts, slMv1.ess*1e3, slUmaxV);
if slHasX2
    fprintf('x2 bench      %8.1f %10.2f %10.3f\n', slM2.OS,  slM2.ts,  slM2.ess*1e3);
    fprintf('x2 VM         %8.1f %10.2f %10.3f\n', slMv2.OS, slMv2.ts, slMv2.ess*1e3);
end
fprintf('RMS(bench - VM): x1 %.3f mm, x2 %.3f mm\n', slRms1*1e3, slRms2*1e3);
fprintf('Specs x1 (bench): %s\n', slChk);
if slStop, fprintf('WARNING: a carriage got close to the travel stops.\n'); end

%% 5) Test number, note, files
if isempty(slOld)
    slN = sl_nextnum(slOutDir, slTag);           % same numbering as the sine tests
    slDay  = char(datetime('now', 'Format', 'yyyy-MM-dd'));
    slBase = sprintf('%s_r%02d_%s', slTag, slN, slDay);
    while isfile(fullfile(slOutDir, [slBase '.mat']))           % never overwrite
        slN = slN + 1;  slBase = sprintf('%s_r%02d_%s', slTag, slN, slDay);
    end
    slDate = string(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
    slNote = input(sprintf('Test %d - note (Enter = none): ', slN), 's');
else
    [~, slBase] = fileparts(slReload);  slBase = [slBase '_vsVM'];
    slN = NaN;  slDate = string(slOld.prova.date);
    slNote = '';  try, slNote = slOld.prova.note; catch, end
end

%% 6) Plots: bench vs virtual bench, one window per plot
% Each figure is also saved as <name>_x1.png, _x2.png, _u.png, _full.png
slXl = [0, min(slTplot, slTend)];
cB = [0 0.35 0.85];  cV = [0.9 0.3 0];
if isnan(slN), slTit = slBase; else, slTit = sprintf('Test %d', slN); end
if isempty(slNote), slSub = ''; else, slSub = ['Note: ' slNote]; end

% --- Figure 1: position of carriage 1 ---
slFig1 = figure('Name', [slBase ' - x1'], 'Color', 'w');
hold on; grid on; box on;
plot(slT1,  slX1*1e3,  '-',  'Color', cB, 'LineWidth', 1.8);
plot(slTv1, slXv1*1e3, '--', 'Color', cV, 'LineWidth', 1.6);
yline(slRef*1e3, 'k--', 'HandleVisibility', 'off');
yline(slRef*1e3*[1-slBand, 1+slBand], 'k:', 'HandleVisibility', 'off');
legend({sprintf('bench (OS %.1f %%, t_s %.2f s)', slM1.OS, slM1.ts), ...
        sprintf('virtual bench (OS %.1f %%, t_s %.2f s)', slMv1.OS, slMv1.ts)}, 'Location', 'southeast');
xlabel('t [s]');  ylabel('x_1 [mm]');  xlim(slXl);
title({sprintf('%s - Carriage 1 - reference %.0f mm - RMS(bench-VM) = %.2f mm', ...
               slTit, slRef*1e3, slRms1*1e3), slSub}, 'Interpreter', 'none');
exportgraphics(slFig1, fullfile(slOutDir, [slBase '_x1.png']), 'Resolution', 150);

% --- Figure 2: position of carriage 2 ---
slFig2 = figure('Name', [slBase ' - x2'], 'Color', 'w');
hold on; grid on; box on;
slLg2 = {};
if slHasX2
    plot(slT2, slX2*1e3, '-', 'Color', cB, 'LineWidth', 1.6);
    slLg2{end+1} = sprintf('bench (OS %.1f %%)', slM2.OS);
end
plot(slTv2, slXv2*1e3, '--', 'Color', cV, 'LineWidth', 1.4);
slLg2{end+1} = sprintf('virtual bench (OS %.1f %%)', slMv2.OS);
yline(slRef*1e3, 'k--', 'HandleVisibility', 'off');
legend(slLg2, 'Location', 'southeast');
xlabel('t [s]');  ylabel('x_2 [mm]');  xlim(slXl);
title({sprintf('%s - Carriage 2 - RMS(bench-VM) = %.2f mm', slTit, slRms2*1e3), slSub}, ...
      'Interpreter', 'none');
exportgraphics(slFig2, fullfile(slOutDir, [slBase '_x2.png']), 'Resolution', 150);

% --- Figure 3: control command ---
slFig3 = figure('Name', [slBase ' - u'], 'Color', 'w');
hold on; grid on; box on;
stairs(slTu,  slU,  '-',  'Color', cB, 'LineWidth', 1.3);
stairs(slTvu, slUv, '--', 'Color', cV, 'LineWidth', 1.2);
yline(slUsat*[-1 1], 'r:', 'HandleVisibility', 'off');
legend({sprintf('bench (max |u| %.3f)', slUmax), sprintf('virtual bench (max |u| %.3f)', slUmaxV)}, ...
       'Location', 'northeast');
xlabel('t [s]');  ylabel('u [-]');  xlim(slXl);
title({sprintf('%s - Command u (motor voltage = 24 V * u) - %d bench samples in saturation', ...
               slTit, slNsat), slSub}, 'Interpreter', 'none');
exportgraphics(slFig3, fullfile(slOutDir, [slBase '_u.png']), 'Resolution', 150);

% --- Figure 4: whole record ---
slFig4 = figure('Name', [slBase ' - whole record'], 'Color', 'w');
hold on; grid on; box on;
plot(slT1,  slX1*1e3,  '-',  'Color', cB, 'LineWidth', 1.1);
plot(slTv1, slXv1*1e3, '--', 'Color', cV, 'LineWidth', 1.0);
if slHasX2, plot(slT2, slX2*1e3, '-', 'Color', [0 0.6 0], 'LineWidth', 0.9); end
yline(slRef*1e3, 'k--', 'HandleVisibility', 'off');
xlabel('t [s]');  ylabel('x [mm]');  xlim([0 slTend]);
if slHasX2, legend({'x_1 bench', 'x_1 VM', 'x_2 bench'}, 'Location', 'southeast');
else,       legend({'x_1 bench', 'x_1 VM'}, 'Location', 'southeast'); end
title({sprintf('%s - Whole record', slTit), slSub}, 'Interpreter', 'none');
exportgraphics(slFig4, fullfile(slOutDir, [slBase '_full.png']), 'Resolution', 150);

%% 7) Save data and register row (new tests only)
if isempty(slOld)
    prova = struct('number', slN, 'date', slDate, 'model_bench', slRealMdl, 'model_vm', slVMMdl, ...
                   'reference_m', slRef, 'u_sat', slUsat, 'integrator_limit', slILim, ...
                   'K_aug', slKstr, 'settling_band', slBand, ...
                   'bench_x1', slM1, 'bench_x2', slM2, 'vm_x1', slMv1, 'vm_x2', slMv2, ...
                   'rms_x1_m', slRms1, 'rms_x2_m', slRms2, 'u_max', slUmax, 'u_max_vm', slUmaxV, ...
                   'n_saturated', slNsat, 'motion_onset_s', slTon, 'spec_check', slChk, 'note', slNote);
    slW = {'dV1Max', 'dV2Max', 'dX1Max', 'dX2Max', 'dIntMax', 'dUMax'};   % LQR weights, if present
    for slI = 1:numel(slW)
        if exist(slW{slI}, 'var'), prova.weights.(slW{slI}) = eval(slW{slI}); end
    end
    dati    = struct('t_x1', slT1,  'x1', slX1,  't_x2', slT2,  'x2', slX2,  't_u', slTu,  'u', slU);
    dati_vm = struct('t_x1', slTv1, 'x1', slXv1, 't_x2', slTv2, 'x2', slXv2, 't_u', slTvu, 'u', slUv);
    slFile = fullfile(slOutDir, [slBase '.mat']);
    save(slFile, 'prova', 'dati', 'dati_vm');
    if ~isempty(slOut), slS.out = slOut;  save(slFile, '-struct', 'slS', '-append'); end

    slRow = table(slN, slDate, string([slBase '.mat']), slRef*1e3, slUsat, slILim, string(slKstr), ...
                  slM1.OS, slM1.ts, slM1.ess*1e3, slMv1.OS, slMv1.ts, slMv1.ess*1e3, ...
                  slM2.OS, slM2.ts, slMv2.OS, slMv2.ts, slRms1*1e3, slRms2*1e3, ...
                  slUmax, slUmaxV, slNsat, string(slChk), slStop, string(slNote), ...
        'VariableNames', {'N', 'DateTime', 'File', 'Ref_mm', 'uSat', 'IntLimit', 'K_aug', ...
                          'OS1_bench', 'ts1_bench', 'ess1_bench_mm', 'OS1_VM', 'ts1_VM', 'ess1_VM_mm', ...
                          'OS2_bench', 'ts2_bench', 'OS2_VM', 'ts2_VM', 'RMS1_mm', 'RMS2_mm', ...
                          'uMax_bench', 'uMax_VM', 'nSat', 'Specs_x1', 'NearStops', 'Note'});
    sl_append(slRow, slReg, fullfile(slOutDir, 'registro_prove_LQR_backup.csv'));
    fprintf('\nSaved: %s.mat, 4 plots %s_*.png and row %d of registro_prove_LQR.xlsx\n', slBase, slBase, slN);
else
    fprintf('\nSaved: 4 plots %s_*.png (re-processed test, data file not changed)\n', slBase);
end

%% Local functions
function [t, y] = sl_get(v, tout)
% Logged signal: timeseries, Structure With Time or Array (time from tout).
t = [];  y = [];
if isempty(v), return; end
if isa(v, 'timeseries')
    t = v.Time;  y = squeeze(v.Data);
elseif isstruct(v) && isfield(v, 'time')
    t = v.time;  y = v.signals(1).values;
elseif isnumeric(v) && ~isempty(tout)
    t = tout;  y = v;
else
    return
end
t = double(t(:));  y = double(y(:));
if numel(t) ~= numel(y), t = [];  y = []; end
end

function [ref, usat, ilim] = sl_params(mdl)
% Reference (Constant or Step at the top level), saturation and integrator limit of a model.
ref = NaN;  usat = NaN;  ilim = NaN;
b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Step');
if ~isempty(b)
    ref = evalin('base', get_param(b{1}, 'After'));
else
    b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Constant');
    for q = 1:numel(b)                                % first connected Constant
        pq = get_param(b{q}, 'PortHandles');
        if get_param(pq.Outport(1), 'Line') ~= -1
            ref = evalin('base', get_param(b{q}, 'Value'));  break
        end
    end
end
b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Saturate');
if ~isempty(b), usat = evalin('base', get_param(b{1}, 'UpperLimit')); end
b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'DiscreteIntegrator');
if ~isempty(b)
    if strcmp(get_param(b{1}, 'LimitOutput'), 'on')
        ilim = evalin('base', get_param(b{1}, 'UpperSaturationLimit'));
    else
        ilim = Inf;
    end
end
end

function c = sl_sine_on(mdl)
% True if a Sine Wave block at the top level of the model is connected.
c = false;
b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Sin');
for q = 1:numel(b)
    ph = get_param(b{q}, 'PortHandles');
    if get_param(ph.Outport(1), 'Line') ~= -1, c = true; return; end
end
end

function n = sl_nextnum(folder, tag)
% Next test number: 1 + the highest rNN among the saved files with this tag (step and sine).
n = 1;
f = dir(fullfile(folder, [tag '*_r*.mat']));
for k = 1:numel(f)
    tk = regexp(f(k).name, '_r(\d+)_', 'tokens', 'once');
    if ~isempty(tk), n = max(n, str2double(tk{1}) + 1); end
end
end

function m = sl_metrics(t, x, r, band)
% Step response indices with respect to the reference r (step at t = 0).
m = struct('OS', NaN, 'ts', NaN, 'ess', NaN, 'xf', NaN, 'xmax', NaN);
if isempty(x) || isnan(r) || r == 0, return; end
m.xf   = mean(x(t >= t(end) - 0.5));
m.xmax = max(abs(x));
m.ess  = r - m.xf;
m.OS   = max(0, (max(sign(r)*x) - abs(r))/abs(r)*100);
k = find(abs(x - r) > band*abs(r), 1, 'last');
if isempty(k), m.ts = 0; elseif k == numel(x), m.ts = NaN; else, m.ts = t(k + 1); end
end

function e = sl_rms(t1, x1, t2, x2)
% RMS of the difference between two records on their common time span.
e = NaN;
if isempty(x1) || isempty(x2), return; end
[t2, iu] = unique(t2);  x2 = x2(iu);
sel = t1 >= t2(1) & t1 <= t2(end);
if ~any(sel), return; end
e = sqrt(mean((x1(sel) - interp1(t2, x2, t1(sel))).^2));
end

function sl_append(row, file, backup)
% Append one row to the Excel register (backup CSV if the file is locked, e.g. open in Excel).
try
    if isfile(file), writetable(row, file, 'WriteMode', 'append'); else, writetable(row, file); end
catch err
    if isfile(backup), writetable(row, backup, 'WriteMode', 'append'); else, writetable(row, backup); end
    warning('%s not written (%s). Is it open in Excel? Row saved in %s.', file, err.message, backup);
end
end

function s = sl_okno(c)
if c, s = 'OK'; else, s = 'NO'; end
end
