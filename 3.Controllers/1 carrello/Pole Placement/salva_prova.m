%% salva_prova - log of a bench test (pole placement, 1 or 2 carriages)
% LAB Mechatronics - Linear Masses.
% Run it right after every test, once the model has been STOPPED (the logged data
% arrive at Stop). It reads them from "out", from "twSim" (twin) or from the loose
% To Workspace variables. It:
%   1. saves the data (and out, if present) + all the parameters of the test in Prove_laboratorio/<tag>_rNN_<date>.mat
%   2. computes overshoot, settling time, steady-state error, max |u| (x1 and x2)
%   3. appends one row to Prove_laboratorio/registro_prove.xlsx
%   4. saves the plot of the test as .png with the same name
% Step tests (Constant or Step reference) and sine tests (Sine Wave reference) are
% recognised automatically. For sine tests it measures gain and phase of x1 (x2)
% with respect to the reference and appends them also to registro_seno.xlsx
% (closed-loop Bode diagram: see bode_misurato.m).
% Gains and poles are read from the workspace (design script); reference, saturation
% and anti-windup limit from the Simulink model. So: do not change the design script
% or the model between the test and salva_prova.
% The test number (rNN) is the one to write on the paper sheet.

%% Settings
spModel = '';                                   % '' = model that produced "out"
spNames = struct('x1', 'x1_log', 'x2', 'x2_log', 'u', 'u_log');   % To Workspace names
spSpec  = struct('OS', 10, 'ts', 0.5, 'ess', 0.1e-3, 'uMax', 0.5); % group specifications
spXstop = 0.029;                                % [m] close to the travel stops (check)
spTplot = 5;                                    % [s] after the step shown in the comparison plots
spSkip  = 3;                                    % [s] sine tests: initial transient not used in the fit
spNper  = 3;                                    % sine tests: periods shown in the zoom plots
spTwin  = false;                                 % also simulate the realistic twin (delay + friction)
spFc    = [0.2442 0.0696 0.0728];               % [N] identified Coulomb friction, carriages 1-3
spVb    = 0.1932;                               % [V] identified brush / driver voltage drop
spV0    = 1e-3;                                 % [m/s] smoothing velocity of sign()
spCpm   = 221570;                               % [counts/m] encoder (quantisation of the twin)

%% 1) Data of the test
% The logged signals can be in three places:
%   a) "out"   (Simulink.SimulationOutput, "Single simulation output" on: default)
%   b) "twSim" (output of the twin created by crea_gemello_PP.m)
%   c) loose variables x1_log, u_log, ... ("Single simulation output" off)
spOut = [];  spSrc = '';
if exist('out', 'var') && isa(out, 'Simulink.SimulationOutput')
    if ~any(strcmp(out.who, spNames.x1))
        error(['"out" exists but does not contain "%s". Variables in out: %s\n' ...
               'Set the right names in spNames at the top of salva_prova.m.'], ...
              spNames.x1, strjoin(out.who, ', '));
    end
    spOut = out;  spSrc = 'out';
elseif exist('twSim', 'var') && isa(twSim, 'Simulink.SimulationOutput')
    spOut = twSim;  spSrc = 'twSim (twin)';
    warning('No "out": using the TWIN simulation (twSim). This is not a bench test.');
end
spTout = [];
if ~isempty(spOut)
    spVars = spOut.who;
    try, spTout = spOut.tout; catch, end
    spRaw = struct();
    for spF = fieldnames(spNames)'
        spNm = spNames.(spF{1});
        if any(strcmp(spVars, spNm)), spRaw.(spF{1}) = spOut.get(spNm); else, spRaw.(spF{1}) = []; end
    end
else
    spSrc = 'workspace variables';
    if exist('tout', 'var'), spTout = tout; end
    spRaw = struct();
    for spF = fieldnames(spNames)'
        spNm = spNames.(spF{1});
        if exist(spNm, 'var'), spRaw.(spF{1}) = eval(spNm); else, spRaw.(spF{1}) = []; end
    end
end
[spT1, spX1] = sp_get(spRaw.x1, spTout);
[spTu, spU]  = sp_get(spRaw.u,  spTout);
[spT2, spX2] = sp_get(spRaw.x2, spTout);
spHasX2 = ~isempty(spX2);
if isempty(spX1) || isempty(spU)
    error(['Test data not found. Looked for "%s" and "%s" in "out", in "twSim" and as ' ...
           'workspace variables.\n - At the bench: press Stop first (data arrive at Stop) and ' ...
           'check the Variable name of the To Workspace blocks.\n - Names used by the script: ' ...
           'spNames at the top of salva_prova.m.'], spNames.x1, spNames.u);
end
if isempty(spModel)
    try, spModel = spOut.SimulationMetadata.ModelInfo.ModelName; catch, spModel = bdroot; end
    if isempty(spModel), spModel = 'unknown_model'; end
end
fprintf('Data read from: %s (model %s)\n', spSrc, spModel);

%% 2) Parameters of the test
spRef = NaN;  spT0 = 0;  spUsat = NaN;  spILim = NaN;  spMode = 'step';
spSin = struct('A', NaN, 'bias', 0, 'w', NaN, 'phi', 0);
try
    if ~bdIsLoaded(spModel), load_system(spModel); end
    b = find_system(spModel, 'SearchDepth', 1, 'BlockType', 'Sin');
    for q = 1:numel(b)                                   % connected Sine Wave -> sine test
        pq = get_param(b{q}, 'PortHandles');
        if get_param(pq.Outport(1), 'Line') ~= -1
            spMode    = 'sine';
            spSin.A   = evalin('base', get_param(b{q}, 'Amplitude'));
            spSin.bias= evalin('base', get_param(b{q}, 'Bias'));
            spSin.w   = evalin('base', get_param(b{q}, 'Frequency'));
            spSin.phi = evalin('base', get_param(b{q}, 'Phase'));
            if ~strcmp(get_param(b{q}, 'SineType'), 'Time based')
                warning('Sine Wave is not "Time based": the analysis assumes it is.');
            end
            break
        end
    end
    if strcmp(spMode, 'step')
        b = find_system(spModel, 'SearchDepth', 1, 'BlockType', 'Step');
        if ~isempty(b)
            spRef = evalin('base', get_param(b{1}, 'After'));
            spT0  = evalin('base', get_param(b{1}, 'Time'));
        else
            b = find_system(spModel, 'SearchDepth', 1, 'BlockType', 'Constant');
            i = find(contains(lower(get_param(b, 'Name')), 'ref'), 1);
            if isempty(i), i = 1; end
            spRef = evalin('base', get_param(b{i}, 'Value'));
        end
    end
    b = find_system(spModel, 'SearchDepth', 1, 'BlockType', 'Saturate');
    if ~isempty(b), spUsat = evalin('base', get_param(b{1}, 'UpperLimit')); end
    b = find_system(spModel, 'SearchDepth', 1, 'BlockType', 'DiscreteIntegrator');
    if ~isempty(b)
        if strcmp(get_param(b{1}, 'LimitOutput'), 'on')
            spILim = evalin('base', get_param(b{1}, 'UpperSaturationLimit'));
        else
            spILim = Inf;
        end
    end
catch spErr
    warning('Parameters not read from the model (%s).', spErr.message);
end
spSine = strcmp(spMode, 'sine');
if spSine
    spRef = spSin.A;                                     % used for display only
    spRfun = @(t) spSin.bias + spSin.A*sin(spSin.w*t + spSin.phi);
    spTsim = spT1(end);
    fprintf('Sine test: f = %.3f Hz, amplitude %.1f mm, bias %.1f mm\n', ...
            spSin.w/2/pi, spSin.A*1e3, spSin.bias*1e3);
else
    if isnan(spRef)
        spRef = round(mean(spX1(spT1 >= spT1(end) - 0.5))*1e3)/1e3;
        warning('Reference not found in the model: assumed %.1f mm.', spRef*1e3);
    end
    spRfun = @(t) spRef*(t >= spT0);
    spTsim = spT0 + max(spTplot, 5);
end
if isnan(spUsat), spUsat = 0.5; end
spK = 'n/a';  spP = 'n/a';
if exist('K_aug', 'var'),     spK = mat2str(round(K_aug, 4)); end
if exist('P_des_aug', 'var'), spP = mat2str(round(P_des_aug(:).', 2)); end

%% 3) Results (step indices; NaN for sine tests)
spNan = sp_metrics([], [], NaN, 0);
if spSine
    spM1 = spNan;  spM2 = spNan;
else
    spM1 = sp_metrics(spT1, spX1, spRef, spT0);
    if spHasX2, spM2 = sp_metrics(spT2, spX2, spRef, spT0); else, spM2 = spNan; end
end
spUmax = max(abs(spU));
spNsat = sum(abs(spU) >= spUsat - 1e-6);
spChk = sprintf('OS %s | ts %s | ess %s | u %s', ...
                sp_okno(spM1.OS <= spSpec.OS), sp_okno(spM1.ts <= spSpec.ts), ...
                sp_okno(abs(spM1.ess) <= spSpec.ess), sp_okno(spUmax < spSpec.uMax));
spStop = max(abs(spX1)) > spXstop || (spHasX2 && max(abs(spX2)) > spXstop);

%% 3b) Ideal model (design script: continuous, no delay, no friction), same reference
spHasTh = exist('sys_cl', 'var') && isa(sys_cl, 'ss');
spMth = spNan;  spMth2 = spNan;  spUth = [];
if spHasTh
    spTth = (0:0.001:spTsim)';
    [spYth, ~, spXth] = lsim(sys_cl, spRfun(spTth), spTth);
    if exist('K_aug', 'var') && size(spXth, 2) == numel(K_aug)
        spUth = -spXth*K_aug(:);                     % u = -K_aug*[x; integral]
    end
    if ~spSine
        spMth = sp_metrics(spTth, spYth(:, 1), spRef, spT0);
        if size(spYth, 2) >= 2, spMth2 = sp_metrics(spTth, spYth(:, 2), spRef, spT0); end
    end
else
    warning('sys_cl not in the workspace: no ideal curve (run the design script first).');
end

%% 3c) Realistic twin: same discrete controller as on the board (Ts, one-sample delay,
%     velocity by backward difference, encoder quantisation, integrator limit, saturation)
%     + identified nonlinear plant (Coulomb friction, brush drop). Not included: static
%     (breakaway) friction, friction compensation blocks, travel stops.
spMtw = spNan;  spMtw2 = spNan;  spHasTw = false;
spNeedTw = {'A', 'B', 'K_aug', 'Kf', 'Kv', 'R', 'Vdc', 'm1'};
if spTwin && all(cellfun(@(v) evalin('base', sprintf('exist(''%s'', ''var'')', v)) == 1, spNeedTw))
    spNq  = size(A, 1)/2;
    spMm  = m1;
    if spNq >= 2, spMm = [m1 m2]; end
    spItr = 1;
    if exist('C_track', 'var'), spItr = find(C_track(spNq+1:2*spNq)); end
    if exist('Ts', 'var'), spTsT = Ts; else, spTsT = 0.01; end
    spILimT = spILim;  if isnan(spILimT), spILimT = Inf; end
    spRvec = spRfun((0:round(spTsim/spTsT) - 1)'*spTsT);
    [spTtw, spXtw, spUtw] = sp_twin(A, B, K_aug, spNq, spItr, Kf, Kv, R, Vdc, spMm, spFc(1:spNq), ...
                                    spVb, spV0, spTsT, spRvec, spUsat, spILimT, spCpm);
    if ~spSine
        spMtw = sp_metrics(spTtw, spXtw(:, 1), spRef, spT0);
        if spNq >= 2, spMtw2 = sp_metrics(spTtw, spXtw(:, 2), spRef, spT0); end
    end
    spHasTw = true;
elseif spTwin
    warning('Twin not simulated: run the design script first (needs %s).', strjoin(spNeedTw, ', '));
end

%% 3d) Sine tests: gain and phase (x / reference) at the excitation frequency
% Least-squares fit y = c0 + a*cos(wt) + b*sin(wt) on an integer number of periods after
% spSkip seconds; G = phasor(x)/phasor(r). Phase in degrees, lag negative.
spG = struct('m1', NaN, 'p1', NaN, 'd1', NaN, 'm2', NaN, 'p2', NaN, 'd2', NaN, ...
             'id_m1', NaN, 'id_p1', NaN, 'id_m2', NaN, 'id_p2', NaN, ...
             'tw_m1', NaN, 'tw_p1', NaN, 'tw_m2', NaN, 'tw_p2', NaN, 'uAmp', NaN, 'nPer', NaN);
if spSine
    w = spSin.w;
    [g, spG.d1, spG.nPer] = sp_sinegain(spT1, spX1, spRfun, w, spSkip);
    [spG.m1, spG.p1] = sp_magph(g);
    if spHasX2
        [g, spG.d2] = sp_sinegain(spT2, spX2, spRfun, w, spSkip);
        [spG.m2, spG.p2] = sp_magph(g);
    end
    [~, ~, ~, spG.uAmp] = sp_sinegain(spTu, spU, spRfun, w, spSkip);
    if spHasTh
        gi = squeeze(freqresp(sys_cl, w));
        [spG.id_m1, spG.id_p1] = sp_magph(gi(1));
        if numel(gi) >= 2, [spG.id_m2, spG.id_p2] = sp_magph(gi(2)); end
    end
    if spHasTw
        g = sp_sinegain(spTtw, spXtw(:, 1), spRfun, w, spSkip);  [spG.tw_m1, spG.tw_p1] = sp_magph(g);
        if size(spXtw, 2) >= 2
            g = sp_sinegain(spTtw, spXtw(:, 2), spRfun, w, spSkip);  [spG.tw_m2, spG.tw_p2] = sp_magph(g);
        end
    end
    spChk = sprintf('SINE f=%.2f Hz A=%.1f mm | x1 %.3f %.0fdeg (ideal %.3f %.0f, twin %.3f %.0f)', ...
                    w/2/pi, spSin.A*1e3, spG.m1, spG.p1, spG.id_m1, spG.id_p1, spG.tw_m1, spG.tw_p1);
    if spHasX2, spChk = [spChk sprintf(' | x2 %.3f %.0fdeg', spG.m2, spG.p2)]; end
end

% %% 4) Test number, note, files
% spDir = fileparts(mfilename('fullpath'));
% if isempty(spDir), spDir = pwd; end
% spOutDir = fullfile(spDir, 'Prove_laboratorio');
% if ~isfolder(spOutDir), mkdir(spOutDir); end
% spReg = fullfile(spOutDir, 'registro_prove.xlsx');
% spRegSin = fullfile(spOutDir, 'registro_seno.xlsx');
% spN = 1;
% if isfile(spReg)
%     try, spN = height(readtable(spReg)) + 1; catch, end
% end
% if contains(spModel, '2masse'), spTag = 'PP2'; else, spTag = 'PP1'; end
% if spSine, spTag = [spTag '_sin' strrep(sprintf('%.2fHz', spSin.w/2/pi), '.', 'p')]; end
% spDay  = char(datetime('now', 'Format', 'yyyy-MM-dd'));
% spDate = string(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
% spBase = sprintf('%s_r%02d_%s', spTag, spN, spDay);
% while ~isempty(dir(fullfile(spOutDir, sprintf('*_r%02d_%s.mat', spN, spDay))))   % never overwrite
%     spN = spN + 1;
%     spBase = sprintf('%s_r%02d_%s', spTag, spN, spDay);
% end
% if spSine
%     fprintf('\nTest %d (%s) - sine %.2f Hz: x1 gain %.3f, phase %.0f deg (ideal %.3f / %.0f deg, twin %.3f / %.0f deg)\n', ...
%             spN, spModel, spSin.w/2/pi, spG.m1, spG.p1, spG.id_m1, spG.id_p1, spG.tw_m1, spG.tw_p1);
% else
%     fprintf('\nTest %d (%s) - x1: OS %.1f %%, ts %.2f s, ess %.3f mm | max|u| %.2f\n', ...
%             spN, spModel, spM1.OS, spM1.ts, spM1.ess*1e3, spUmax);
% end
% spNote = input('Note on the test (Enter = none): ', 's');
% if startsWith(spSrc, 'twSim'), spNote = strtrim(['[TWIN] ' spNote]); end
% 
% prova = struct('number', spN, 'date', spDate, 'model', spModel, 'type', spMode, ...
%                'reference_m', spRef, 'step_time_s', spT0, 'sine', spSin, ...
%                'u_sat', spUsat, 'integrator_limit', spILim, 'K_aug', spK, 'poles', spP, ...
%                'results_x1', spM1, 'results_x2', spM2, 'theory_x1', spMth, 'theory_x2', spMth2, ...
%                'twin_x1', spMtw, 'twin_x2', spMtw2, 'sine_gain_phase', spG, ...
%                'u_max', spUmax, 'n_saturated', spNsat, 'spec_check', spChk, 'note', spNote);
% dati = struct('t_x1', spT1, 'x1', spX1, 't_x2', spT2, 'x2', spX2, 't_u', spTu, 'u', spU);
% spFile = fullfile(spOutDir, [spBase '.mat']);
% save(spFile, 'prova', 'dati');
% if ~isempty(spOut), spS.out = spOut; save(spFile, '-struct', 'spS', '-append'); end

%% 5) Rows of the registers
spRow = table(spN, spDate, string(spModel), string([spBase '.mat']), spRef*1e3, spUsat, spILim, ...
              string(spP), string(spK), spM1.OS, spM1.ts, spM1.ess*1e3, spM1.xmax*1e3, ...
              spM2.OS, spM2.ts, spM2.ess*1e3, spUmax, spNsat, string(spChk), spStop, string(spNote), ...
    'VariableNames', {'N', 'DateTime', 'Model', 'File', 'Ref_mm', 'uSat', 'IntLimit', ...
                      'Poles', 'K_aug', 'OS1_pct', 'ts1_s', 'ess1_mm', 'max1_mm', ...
                      'OS2_pct', 'ts2_s', 'ess2_mm', 'uMax', 'nSat', 'Specs_x1', 'NearStops', 'Note'});
sp_append(spRow, spReg, fullfile(spOutDir, 'registro_prove_backup.csv'));
if spSine
    spRowS = table(spN, spDate, string(spModel), string([spBase '.mat']), spSin.w/2/pi, ...
                   spSin.A*1e3, spSin.bias*1e3, spG.nPer, spG.m1, spG.p1, spG.m2, spG.p2, ...
                   spG.id_m1, spG.id_p1, spG.id_m2, spG.id_p2, spG.tw_m1, spG.tw_p1, spG.tw_m2, spG.tw_p2, ...
                   spG.uAmp, spG.d1, spNsat, string(spNote), ...
        'VariableNames', {'N', 'DateTime', 'Model', 'File', 'f_Hz', 'A_mm', 'Bias_mm', 'nPeriods', ...
                          'G1', 'ph1_deg', 'G2', 'ph2_deg', 'G1_ideal', 'ph1_ideal', 'G2_ideal', 'ph2_ideal', ...
                          'G1_twin', 'ph1_twin', 'G2_twin', 'ph2_twin', 'uAmp', 'distortion1', 'nSat', 'Note'});
    sp_append(spRowS, spRegSin, fullfile(spOutDir, 'registro_seno_backup.csv'));
end

%% 6) Plot of the test: measured vs ideal model vs twin (zoom) + whole record
spFig = figure('Name', spBase, 'Position', [100 80 900 820]);
if spSine
    spXl = [max(0, spT1(end) - spNper*2*pi/spSin.w), spT1(end)];
else
    spXl = [0, spT0 + spTplot];
end
subplot(3,1,1); hold on; grid on;
if spSine
    plot(spT1, spRfun(spT1)*1e3, 'k-', 'LineWidth', 1.0);  spLg = {'reference'};
    plot(spT1, spX1*1e3, 'b', 'LineWidth', 1.6);
    spLg{end+1} = sprintf('x_1 measured (|G| %.3f, %.0f deg)', spG.m1, spG.p1);
    if spHasX2
        plot(spT2, spX2*1e3, 'Color', [0 0.6 0], 'LineWidth', 1.3);
        spLg{end+1} = sprintf('x_2 measured (|G| %.3f, %.0f deg)', spG.m2, spG.p2);
    end
    if spHasTh
        plot(spTth, spYth(:, 1)*1e3, 'r-', 'LineWidth', 1.3);
        spLg{end+1} = sprintf('x_1 ideal model (|G| %.3f, %.0f deg)', spG.id_m1, spG.id_p1);
    end
    if spHasTw
        plot(spTtw, spXtw(:, 1)*1e3, '-', 'Color', [0.85 0.45 0], 'LineWidth', 1.4);
        spLg{end+1} = sprintf('x_1 twin: delay + friction (|G| %.3f, %.0f deg)', spG.tw_m1, spG.tw_p1);
    end
    title(sprintf('Test %d - %s - sine %.2f Hz, amplitude %.1f mm', spN, ...
                  strrep(spModel, '_', '\_'), spSin.w/2/pi, spSin.A*1e3));
else
    plot(spT1, spX1*1e3, 'b', 'LineWidth', 1.6);
    spLg = {sprintf('x_1 measured (OS %.1f %%, t_s %.2f s)', spM1.OS, spM1.ts)};
    if spHasX2
        plot(spT2, spX2*1e3, 'Color', [0 0.6 0], 'LineWidth', 1.3);
        spLg{end+1} = sprintf('x_2 measured (OS %.1f %%, t_s %.2f s)', spM2.OS, spM2.ts);
    end
    if spHasTh
        plot(spTth, spYth(:, 1)*1e3, 'r-', 'LineWidth', 1.3);
        spLg{end+1} = sprintf('x_1 ideal model (OS %.1f %%, t_s %.2f s)', spMth.OS, spMth.ts);
    end
    if spHasTw
        plot(spTtw, spXtw(:, 1)*1e3, '-', 'Color', [0.85 0.45 0], 'LineWidth', 1.4);
        spLg{end+1} = sprintf('x_1 twin: delay + friction (OS %.1f %%, t_s %.2f s)', spMtw.OS, spMtw.ts);
        if size(spXtw, 2) >= 2 && spHasX2
            plot(spTtw, spXtw(:, 2)*1e3, '-', 'Color', [0.5 0.3 0], 'LineWidth', 1.2);
            spLg{end+1} = sprintf('x_2 twin (OS %.1f %%, t_s %.2f s)', spMtw2.OS, spMtw2.ts);
        end
    end
    yline(spRef*1e3, 'k--', 'HandleVisibility', 'off');
    yline(spRef*1e3*[0.98 1.02], 'k:', 'HandleVisibility', 'off');
    title(sprintf('Test %d - %s - reference %.0f mm', spN, strrep(spModel, '_', '\_'), spRef*1e3));
end
xlim(spXl);  ylabel('x [mm]');  legend(spLg, 'Location', 'southeast');
subplot(3,1,2); hold on; grid on;
stairs(spTu, spU, 'k', 'LineWidth', 1.2);  spLgU = {'u measured'};
if ~isempty(spUth), plot(spTth, spUth, 'r-', 'LineWidth', 1.2);  spLgU{end+1} = 'u ideal model'; end
if spHasTw, stairs(spTtw, spUtw, '-', 'Color', [0.85 0.45 0], 'LineWidth', 1.2);  spLgU{end+1} = 'u twin'; end
yline(spUsat*[-1 1], 'r:', 'HandleVisibility', 'off');
xlim(spXl);  ylabel('u [-]');  legend(spLgU, 'Location', 'northeast');
title(sprintf('Command u: max |u| = %.2f, %d samples in saturation', spUmax, spNsat));
subplot(3,1,3); hold on; grid on;
if spSine, plot(spT1, spRfun(spT1)*1e3, 'k-', 'LineWidth', 0.8); end
plot(spT1, spX1*1e3, 'b', 'LineWidth', 1.1);
if spHasX2, plot(spT2, spX2*1e3, 'Color', [0 0.6 0], 'LineWidth', 1.0); end
if ~spSine, yline(spRef*1e3, 'k--'); end
ylabel('x [mm]');  xlabel('t [s]');  title('Whole record');
if ~isempty(spNote)
    sgtitle(sprintf('Test %d - note: %s', spN, spNote), 'Interpreter', 'none', 'FontSize', 10);
end
exportgraphics(spFig, fullfile(spOutDir, [spBase '.png']), 'Resolution', 150);

%% 7) Summary
fprintf('Saved: %s (.mat, .png) and row %d of registro_prove.xlsx\n', spBase, spN);
if spSine
    fprintf('Sine %.2f Hz, %d periods fitted (after %.0f s):\n', spSin.w/2/pi, spG.nPer, spSkip);
    fprintf('  x1 measured %.3f / %5.0f deg | ideal %.3f / %5.0f deg | twin %.3f / %5.0f deg\n', ...
            spG.m1, spG.p1, spG.id_m1, spG.id_p1, spG.tw_m1, spG.tw_p1);
    if spHasX2
        fprintf('  x2 measured %.3f / %5.0f deg | ideal %.3f / %5.0f deg | twin %.3f / %5.0f deg\n', ...
                spG.m2, spG.p2, spG.id_m2, spG.id_p2, spG.tw_m2, spG.tw_p2);
    end
    fprintf('  amplitude of u: %.3f. Row added to registro_seno.xlsx\n', spG.uAmp);
    if spG.d1 > 0.2
        fprintf('  WARNING: x1 is not sinusoidal (distortion %.2f): friction or saturation, gain/phase less reliable.\n', spG.d1);
    end
    if spG.uAmp < 0.02
        fprintf('  WARNING: amplitude of u below 0.02, inside the friction/driver dead band: increase the amplitude.\n');
    end
else
    fprintf('Specs x1: %s\n', spChk);
    if spHasTh, fprintf('Ideal model x1 (script): OS %.1f %%, ts %.2f s\n', spMth.OS, spMth.ts); end
    if spHasTw, fprintf('Twin x1 (delay + friction): OS %.1f %%, ts %.2f s\n', spMtw.OS, spMtw.ts); end
    if spHasX2
        fprintf('x2: OS %.1f %%, ts %.2f s, ess %.3f mm\n', spM2.OS, spM2.ts, spM2.ess*1e3);
    end
end
if spStop, fprintf('WARNING: the carriage got close to the travel stops.\n'); end

%% Local functions
function [t, y] = sp_get(v, tout)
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

function m = sp_metrics(t, x, r, t0)
% Step response indices with respect to the reference r (step at t0).
m = struct('OS', NaN, 'ts', NaN, 'ess', NaN, 'xf', NaN, 'xmax', NaN);
if isempty(x) || isnan(r), return; end
sel = t >= t0;  t = t(sel) - t0;  x = x(sel);
m.xf   = mean(x(t >= t(end) - 0.5));
m.xmax = max(abs(x));
m.ess  = r - m.xf;
if r == 0, return; end
m.OS = max(0, (max(sign(r)*x) - abs(r))/abs(r)*100);
k = find(abs(x - r) > 0.02*abs(r), 1, 'last');
if isempty(k), m.ts = 0; elseif k == numel(x), m.ts = NaN; else, m.ts = t(k + 1); end
end

function [G, dist, nPer, ampY] = sp_sinegain(t, y, rfun, w, tSkip)
% Ratio of the phasors of y and of the reference at w, on an integer number of periods
% after tSkip (end of the record). dist = residual of the sine fit / sine amplitude.
G = NaN;  dist = NaN;  nPer = 0;  ampY = NaN;
if isempty(y), return; end
T = 2*pi/w;  nPer = floor((t(end) - tSkip)/T);
if nPer < 2
    warning('Less than 2 periods after %.0f s: record longer or lower spSkip.', tSkip);  return
end
sel = t >= t(end) - nPer*T;
[Y, ampY, dist] = sp_phasor(t(sel), y(sel), w);
Rr = sp_phasor(t(sel), rfun(t(sel)), w);
G = Y/Rr;
end

function [Y, amp, rel] = sp_phasor(t, y, w)
% y ~ c0 + a*cos(wt) + b*sin(wt) = c0 + |Y|*sin(wt + angle(Y))
M = [ones(numel(t), 1), cos(w*t(:)), sin(w*t(:))];
c = M\y(:);
Y = c(3) + 1i*c(2);  amp = abs(Y);
rel = norm(y(:) - M*c)/max(norm(M(:, 2:3)*c(2:3)), eps);
end

function [mg, ph] = sp_magph(G)
% Magnitude and phase in degrees, phase lag as negative angle (range -340..+20 deg).
mg = abs(G);  ph = angle(G)*180/pi;
if ph > 20, ph = ph - 360; end
end

function sp_append(row, file, backup)
% Append one row to an Excel register (backup CSV if the file is locked, e.g. open in Excel).
try
    if isfile(file), writetable(row, file, 'WriteMode', 'append'); else, writetable(row, file); end
catch err
    if isfile(backup), writetable(row, backup, 'WriteMode', 'append'); else, writetable(row, backup); end
    warning(['%s not written (%s). Is it open in Excel? Row saved in %s: ' ...
             'copy it into the register later.'], file, err.message, backup);
end
end

function [t, X, U] = sp_twin(A, B, K, nq, itr, Kf, Kv, R, Vdc, m, Fc, Vb, v0, Ts, rvec, uSat, iLim, cpm)
% Discrete controller as on the board + identified nonlinear plant (100 sub-steps/sample).
% States of A: [v1..vn, x1..xn]. Controller: u = xI - Kvel*v - Kpos*x, xI(k) = xI(k-1) + Ts*Ki*e(k-1)
% (forward Euler, gain before the integrator, limited to +-iLim), v = backward difference of the
% quantised positions, u applied one sample later (computation delay). rvec = reference samples.
K = K(:).';  Kvel = K(1:nq);  Kpos = K(nq+1:2*nq);  Ki = -K(end);
Am = A;  Am(1, 1) = A(1, 1) + (Kf*Kv/R)/m(1);           % back-EMF moved into the armature equation
Bf = B/(Vdc*Kf/R);                                       % input = motor force [N]
nx = 2*nq;  x = zeros(nx, 1);  xI = 0;  ep = 0;  yp = zeros(nq, 1);  ud = 0;
n  = numel(rvec);  X = zeros(n, nq);  U = zeros(n, 1);  h = Ts/100;
for k = 1:n
    y  = round(x(nq+1:nx)*cpm)/cpm;                       % encoder
    if k > 1, v = (y - yp)/Ts; else, v = zeros(nq, 1); end
    yp = y;
    e  = rvec(k) - y(itr);
    xI = min(max(xI + Ts*Ki*ep, -iLim), iLim);  ep = e;
    u  = min(max(xI - Kvel*v - Kpos*y, -uSat), uSat);
    X(k, :) = y.';  U(k) = u;
    ua = ud;  ud = u;                                     % one-sample delay
    for s = 1:100
        ee = Vdc*ua - Kv*x(1);
        ia = sign(ee)*max(abs(ee) - Vb, 0)/R;
        xd = Am*x + Bf*(Kf*ia);
        for j = 1:nq, xd(j) = xd(j) - Fc(j)/m(j)*tanh(x(j)/v0); end
        x(1:nq)    = x(1:nq) + h*xd(1:nq);                % semi-implicit Euler
        x(nq+1:nx) = x(nq+1:nx) + h*x(1:nq);
    end
end
t = (0:n-1).'*Ts;
end

function s = sp_okno(c)
if c, s = 'OK'; else, s = 'NO'; end
end
