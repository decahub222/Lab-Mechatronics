%% salva_prova_LQG_KBFdist_NC_3masse - log of an LQG STEP bench test, 3 masses, NON-COLLOCATED, KBF with disturbance states
% Copy of salva_prova_LQG_noncol_3masse.m (Momo) for the models with the Kalman filter augmented with the
% three disturbance forces f1, f2, f3 (LQG_KBFdist_NonCollocato_3masse.m). Changes: model names, 9-state
% KBF accepted, ideal model with the augmented filter and K_dist, f_hat (fhat_log, 3 signals) read,
% saved and plotted.
% ---------------------------------------------------------------------------------------------------
% Original header:
% LAB Mechatronics - Linear Masses - 3 carriages (S1 frame-carriage 1, S2 carriages 1-2, S3 carriages 2-3,
% no brass weights). LQR with integral action + discrete Kalman filter (KBF), integral action on x3,
% K_ff = 1/dcgain(Gp3). Actuated carriage: x1, tracked carriage: x3.
% STEP tests only (Constant reference). Virtual bench only, without bench data: simula_VM_LQG_noncol_3masse.m.
% Other configuration: salva_prova_LQG_col_3masse.m. Same structure as salva_prova_KBF_noncol.m (2 masses).
%
% OPTIONAL (once, in Simulink) - Kalman filter estimates
%   In LQG_NonCollocato_Real_3masse.slx AND LQG_NonCollocato_VM_3masse.slx add a To Workspace block on the output
%   of the KBF subsystem (the line KBF -> Gain2 = -K_pp):
%       Variable name 'xhat_log', Save format 'Timeseries', Sample time -1.
%   The KBF output is the one-step predicted state xhat = [v1; v2; v3; x1; x2; x3] (C = eye(6), D = 0).
%   Without it the script still works, but it saves and plots only x1, x2, x3, u.
%
% HOW TO USE (new test)
%   1. Run the design script LQG_NonCollocato_3masse.m (K_pp, K_i, A_kbf_d, B_kbf_d, Ad, Bd, Gp3 in the workspace).
%   2. Run the test at the bench with LQG_NonCollocato_Real_3masse (Monitor & Tune), then press STOP
%      (the To Workspace data arrive at Stop).
%   3. Run this script. It:
%      a) reads x1_log, x2_log, x3_log, u_log (and xhat_log) from "out" or from the workspace;
%      b) simulates the virtual bench LQG_NonCollocato_VM_3masse with the same gains, KBF, reference and
%         duration, and the ideal model (linear discrete LQG, section 3b);
%      c) computes OS, settling time, steady-state error of x1, x2, x3, max |u|, RMS bench - VM and,
%         if xhat_log exists, the RMS of measured - estimated position and velocity of each carriage;
%      d) shows the plots in separate windows (x1, x2, x3, u, whole record, KBF x1-x3, KBF v1-v3) and
%         saves everything in Prove_laboratorio: LQG3noncol_rNN_<date>.mat, one .png per plot and one row in
%         registro_prove_LQG3_noncol.xlsx.
%   Do not change the design script or the models between the test and this script.
%
% RE-PROCESS AN OLD TEST
%   kbReload = name of a .mat saved earlier by this script: data, gains and KBF matrices from the file,
%   the VM and the ideal model are simulated again; the plots are redrawn as <old name>_re_*.png
%   (.mat and register not changed).

%% Settings
kbReload     = '';                                % '' = new test; or name of a .mat in Prove_laboratorio
kbRealMdl    = 'LQG_KBFdist_NonCollocato_Real_3masse';    % bench model
kbVMMdl      = 'LQG_KBFdist_NonCollocato_VM_3masse';      % virtual bench model ('' = no comparison)
kbDesign     = 'LQG_KBFdist_NonCollocato_3masse';         % design script
kbConf       = 'LQG 3 masses non-collocated';     % shown in the plot titles
kbTrack      = 3;                                 % tracked carriage (integral action on x3)
kbNames      = struct('x', {{'x1_log', 'x2_log', 'x3_log'}}, 'u', 'u_log', 'xh', 'xhat_log', 'fh', 'fhat_log');  % To Workspace names
kbSpec       = struct('OS', 10, 'ts', 0.5, 'ess', 0.1e-3, 'uMax', 0.5);  % specs on the tracked carriage (same as 1-2 masses)
kbBand       = 0.02;                              % settling band for ts (0.02 = 2 %, 0.05 = 5 %)
kbTplot      = 10;                                % [s] window shown in the zoomed plots
kbXstop      = 0.029;                             % [m] close to the travel stops (check)
kbTag        = 'LQG3noncolKd';                      % prefix of the saved files
kbRegName    = 'registro_prove_LQG3_noncol_KBFdist';      % Excel register (in Prove_laboratorio)
kbNc         = 3;                                 % number of carriages
kbTs         = 0.01;                              % [s] sample time of the models

%% 0) Folders
kbDir = fileparts(mfilename('fullpath'));
if isempty(kbDir), kbDir = pwd; end
kbOutDir = fullfile(kbDir, 'Prove_laboratorio');
if ~isfolder(kbOutDir), mkdir(kbOutDir); end
kbReg   = fullfile(kbOutDir, [kbRegName '.xlsx']);
kbHasVM = ~isempty(kbVMMdl);
kbNs    = 2*kbNc;                                 % number of physical states [v1..vN; x1..xN]

%% 1) Bench data
kbOut = [];  kbSrc = '';  kbOld = [];  kbTout = [];
kbT = cell(1, kbNc);  kbX = cell(1, kbNc);  kbTu = [];  kbU = [];  kbTh = [];  kbXh = [];  kbTf = [];  kbFh = [];
if ~isempty(kbReload)
    kbFileOld = kbReload;
    if ~isfile(kbFileOld), kbFileOld = fullfile(kbOutDir, kbReload); end
    kbOld = load(kbFileOld);
    for kbJ = 1:kbNc
        kbT{kbJ} = kbOld.dati.(sprintf('t_x%d', kbJ));  kbX{kbJ} = kbOld.dati.(sprintf('x%d', kbJ));
    end
    kbTu = kbOld.dati.t_u;   kbU  = kbOld.dati.u;
    kbTh = kbOld.dati.t_xh;  kbXh = kbOld.dati.xh;
    if isfield(kbOld.dati, 'fh'), kbTf = kbOld.dati.t_fh;  kbFh = kbOld.dati.fh; end
    kbSrc = ['file ' kbReload];
else
    kbAll = [kbNames.x, {kbNames.u, kbNames.xh, kbNames.fh}];   % x1..xN, u, xhat, f_hat
    kbRaw = cell(size(kbAll));
    % "out" is used only if it comes from a bench run (external mode). A Normal-mode run of the bench
    % model (Run button instead of Monitor & Tune) leaves an "out" with the encoders at zero: ignored.
    kbUseOut = exist('out', 'var') && isa(out, 'Simulink.SimulationOutput');
    if kbUseOut
        kbMode = '';
        try, kbMode = out.SimulationMetadata.ModelInfo.SimulationMode; catch, end
        if ~isempty(kbMode) && ~contains(lower(kbMode), 'external')
            kbUseOut = false;
            warning(['"out" comes from a %s-mode simulation (%s), not from the bench: ignored, the bench data ' ...
                     'are read from the workspace variables (%s, ...). Use "clear out" after a Normal-mode run.'], ...
                    kbMode, char(out.SimulationMetadata.TimingInfo.WallClockTimestampStart), kbNames.x{1});
        end
    end
    if kbUseOut
        if ~any(strcmp(out.who, kbNames.x{kbTrack}))
            error('"out" does not contain "%s". Variables in out: %s', kbNames.x{kbTrack}, strjoin(out.who, ', '));
        end
        kbOut = out;  kbSrc = 'out';
        try, kbTout = kbOut.tout; catch, end
        for kbI = 1:numel(kbAll)
            if any(strcmp(kbOut.who, kbAll{kbI})), kbRaw{kbI} = kbOut.get(kbAll{kbI}); end
        end
        try
            kbMdlOut = kbOut.SimulationMetadata.ModelInfo.ModelName;
            if ~strcmp(kbMdlOut, kbRealMdl)
                warning('"out" comes from model %s, not from the bench model %s.', kbMdlOut, kbRealMdl);
            end
        catch
        end
    else
        kbSrc = 'workspace variables';
        if exist('tout', 'var'), kbTout = tout; end
        for kbI = 1:numel(kbAll)
            if exist(kbAll{kbI}, 'var'), kbRaw{kbI} = eval(kbAll{kbI}); end
        end
    end
    for kbJ = 1:kbNc, [kbT{kbJ}, kbX{kbJ}] = kb_get(kbRaw{kbJ}, kbTout); end
    [kbTu, kbU]  = kb_get(kbRaw{kbNc+1}, kbTout);
    [kbTh, kbXh] = kb_getm(kbRaw{kbNc+2}, kbTout, kbNs);
    [kbTf, kbFh] = kb_getm(kbRaw{kbNc+3}, kbTout, kbNc);     % f_hat [N], one column per carriage
end
if isempty(kbX{kbTrack}) || isempty(kbU)
    error(['Bench data not found (%s, %s). Press Stop at the bench first, and check the ' ...
           'Variable name of the To Workspace blocks (kbNames).'], kbNames.x{kbTrack}, kbNames.u);
end
kbHasX  = ~cellfun(@isempty, kbX);
kbHasXh = ~isempty(kbXh);
for kbJ = find(~kbHasX)
    warning('"%s" not found: carriage %d not saved.', kbNames.x{kbJ}, kbJ);
end
if ~kbHasXh
    warning(['"%s" not found: KBF estimates not saved. Add a To Workspace "%s" (Timeseries) on the ' ...
             'output of the KBF subsystem (see the header of this script).'], kbNames.xh, kbNames.xh);
end
kbTend = kbT{kbTrack}(end);
fprintf('Bench data read from: %s (%.1f s of record)\n', kbSrc, kbTend);

%% 2) Parameters of the test (from the bench model) and gains
kbRef = NaN;  kbUsat = NaN;  kbILim = NaN;  kbKff = NaN;
if ~bdIsLoaded(kbRealMdl), load_system(fullfile(kbDir, [kbRealMdl '.slx'])); end
if isempty(kbReload) && kb_sine_on(kbRealMdl)
    error('The Sine Wave is connected in %s: this script is for STEP tests only.', kbRealMdl);
end
if isempty(kbOld)
    try
        [kbRef, kbUsat, kbILim] = kb_params(kbRealMdl);
    catch kbErr
        warning('Parameters not read from %s (%s).', kbRealMdl, kbErr.message);
    end
    try, kbKff = evalin('base', get_param([kbRealMdl '/K_ff'], 'Gain')); catch, end
else
    kbRef = kbOld.prova.reference_m;  kbUsat = kbOld.prova.u_sat;
    kbILim = kbOld.prova.integrator_limit;  kbKff = kbOld.prova.K_ff;
end
kbTtr = kbT{kbTrack};  kbXtr = kbX{kbTrack};              % tracked carriage
if isnan(kbRef)
    kbRef = round(mean(kbXtr(kbTtr >= kbTtr(end) - 0.5))*1e3)/1e3;
    warning('Reference not found in the model: assumed %.1f mm.', kbRef*1e3);
end
if isnan(kbUsat), kbUsat = 0.5; end

% Gains and KBF matrices used in the test (the models read K_pp, K_i, A_kbf_d, B_kbf_d)
kbVars = {'K_pp', 'K_i', 'A_kbf_d', 'B_kbf_d', 'K_dist'};
kbBak  = struct();
if ~isempty(kbOld)                               % re-process: put the saved ones in the workspace
    for kbI = 1:numel(kbVars)
        if exist(kbVars{kbI}, 'var'), kbBak.(kbVars{kbI}) = eval(kbVars{kbI}); end
    end
    kbKaug = kbOld.prova.K_aug_num;
    K_pp = kbKaug(1:kbNs);  K_i = -kbKaug(kbNs+1);
    if isfield(kbOld.prova, 'kbf') && isfield(kbOld.prova.kbf, 'A_kbf_d')
        A_kbf_d = kbOld.prova.kbf.A_kbf_d;  B_kbf_d = kbOld.prova.kbf.B_kbf_d;
        if isfield(kbOld.prova.kbf, 'K_dist'), K_dist = kbOld.prova.kbf.K_dist; end
    end
else
    if ~exist('K_pp', 'var') || ~exist('K_i', 'var') || ~exist('A_kbf_d', 'var')
        error('K_pp, K_i or A_kbf_d not in the workspace: run %s.m first.', kbDesign);
    end
    if numel(K_pp) ~= kbNs || ~ismember(size(A_kbf_d, 1), [kbNs, kbNs+kbNc])
        error(['K_pp has %d elements and A_kbf_d is %dx%d: the workspace holds the design of another ' ...
               'configuration (expected %d states). Run %s.m first.'], numel(K_pp), size(A_kbf_d, 1), ...
              size(A_kbf_d, 2), kbNs, kbDesign);
    end
    if exist('C_track', 'var') && numel(C_track) == kbNs && find(C_track(kbNc+1:end)) ~= kbTrack
        error(['C_track in the workspace tracks x%d, this script expects x%d: the workspace holds the ' ...
               'other configuration. Run %s.m first.'], find(C_track(kbNc+1:end)), kbTrack, kbDesign);
    end
    kbKaug = [K_pp(:).', -K_i];
end
kbKstr = mat2str(round(kbKaug, 4));
fprintf('Gains: K_aug = %s, K_ff = %.4f, reference %.1f mm, u_sat = %.2f\n', ...
        kbKstr, kbKff, kbRef*1e3, kbUsat);

% Motion onset (if the enable switch was turned on after the start, the bench lags the VM)
kbTon = kbTtr(find(abs(kbXtr) > 0.02*abs(kbRef), 1, 'first'));
if isempty(kbTon), kbTon = NaN; end
if kbTon > 0.1
    warning(['x%d starts moving only at t = %.2f s: probably the enable switch was turned on after ' ...
             'the start (the integrator may have wound up meanwhile).'], kbTrack, kbTon);
end
if all(cellfun(@(x) isempty(x) || max(abs(x)) == 0, kbX))
    warning(['The encoders read ZERO for the whole record while max|u| = %.3f: the carriages did not ' ...
             'move or were not measured. Check the enable switch / motor power, the reset switch (must be 0) ' ...
             'and the encoder cables. This test is not valid.'], max(abs(kbU)));
end

%% 3) Virtual bench simulation (same gains, KBF, reference and duration)
kbTv = cell(1, kbNc);  kbXv = cell(1, kbNc);  kbTvu = [];  kbUv = [];  kbTvh = [];  kbXvh = [];
if kbHasVM
    if ~bdIsLoaded(kbVMMdl), load_system(fullfile(kbDir, [kbVMMdl '.slx'])); end
    try
        [kbRefVM, kbUsatVM, kbILimVM] = kb_params(kbVMMdl);
        if abs(kbRefVM - kbRef) > 1e-9 || abs(kbUsatVM - kbUsat) > 1e-9 || ~isequal(kbILimVM, kbILim)
            warning(['Bench and VM models differ: reference %.1f / %.1f mm, u_sat %.2f / %.2f, ' ...
                     'integrator limit %.2f / %.2f. Align the two models.'], ...
                    kbRef*1e3, kbRefVM*1e3, kbUsat, kbUsatVM, kbILim, kbILimVM);
        end
    catch
    end
    kb_enc_check(kbVMMdl, kbNc);
    fprintf('Simulating %s for %.1f s...\n', kbVMMdl, kbTend);
    kbVM = sim(kbVMMdl, 'StopTime', num2str(kbTend, '%.4f'), 'ReturnWorkspaceOutputs', 'on');
    kbTvo = [];  try, kbTvo = kbVM.tout; catch, end
    for kbJ = 1:kbNc
        if any(strcmp(kbVM.who, kbNames.x{kbJ})), [kbTv{kbJ}, kbXv{kbJ}] = kb_get(kbVM.get(kbNames.x{kbJ}), kbTvo); end
    end
    [kbTvu, kbUv] = kb_get(kbVM.get(kbNames.u), kbTvo);
    if any(strcmp(kbVM.who, kbNames.xh)), [kbTvh, kbXvh] = kb_getm(kbVM.get(kbNames.xh), kbTvo, kbNs); end
end

%% 3b) Ideal model: linear discrete LQG
% Same controller as the bench model (K_pp on the KBF estimate, K_i + Discrete-Time Integrator, K_ff,
% saturation, KBF with or without a Unit Delay on u, read from the bench model) and same sampling
% Ts = 0.01 s, on the LINEAR plant Ad, Bd of the design script (c2d ZOH): no Coulomb friction, no encoder
% quantization, no actuation delay. Bench vs ideal = effect of the non-ideal physics.
kbTi = [];  kbXi = cell(1, kbNc);  kbUi = [];
kbIdUD = false;                                  % the 3-mass models feed u to the KBF without Unit Delay
if isempty(kbOld)
    try, kbIdUD = kb_kbf_ud(kbRealMdl); catch, end
elseif isfield(kbOld.prova, 'kbf_input_delay')
    kbIdUD = kbOld.prova.kbf_input_delay;
end
kbAdI = [];  kbBdI = [];
if ~isempty(kbOld) && isfield(kbOld.prova, 'kbf') && isfield(kbOld.prova.kbf, 'Ad')
    kbAdI = kbOld.prova.kbf.Ad;  kbBdI = kbOld.prova.kbf.Bd;
elseif exist('Ad', 'var') && exist('Bd', 'var') && size(Ad, 1) == kbNs
    kbAdI = Ad;  kbBdI = Bd;
end
if isempty(kbAdI) || isnan(kbRef)
    warning('Ad, Bd (design script) not available: no ideal model.');
else
    kbKd = 0;  if exist('K_dist', 'var'), kbKd = K_dist; end
    [kbTi, kbYi, kbUi] = kb_ideal(kbAdI, kbBdI, A_kbf_d, B_kbf_d, K_pp, K_i, kbKff, kbRef, kbUsat, ...
                                  kbILim, kbTrack, kbIdUD, kbTs, kbTend, kbKd);
    for kbJ = 1:kbNc, kbXi{kbJ} = kbYi(:, kbJ); end
    if kbIdUD, kbS = 'u delayed by one sample (Unit Delay)'; else, kbS = 'u not delayed'; end
    fprintf('Ideal model: linear discrete LQG, KBF input %s\n', kbS);
end

for kbI = fieldnames(kbBak)', eval([kbI{1} ' = kbBak.(kbI{1});']); end   % restore the design values

%% 4) Results
kbMb = cell(1, kbNc);  kbMv = cell(1, kbNc);  kbMi = cell(1, kbNc);
for kbJ = 1:kbNc
    kbMb{kbJ} = kb_metrics(kbT{kbJ},  kbX{kbJ},  kbRef, kbBand);
    kbMv{kbJ} = kb_metrics(kbTv{kbJ}, kbXv{kbJ}, kbRef, kbBand);
    kbMi{kbJ} = kb_metrics(kbTi,      kbXi{kbJ}, kbRef, kbBand);
end
kbMtr   = kbMb{kbTrack};
kbUmax  = max(abs(kbU));
kbUmaxV = NaN;  if ~isempty(kbUv), kbUmaxV = max(abs(kbUv)); end
kbNsat  = sum(abs(kbU) >= kbUsat - 1e-6);
kbRmsVM = NaN(1, kbNc);                                     % [m] bench - VM
for kbJ = 1:kbNc, kbRmsVM(kbJ) = kb_rms(kbT{kbJ}, kbX{kbJ}, kbTv{kbJ}, kbXv{kbJ}); end
kbChk = sprintf('x%d: OS %s | ts %s | ess %s | u %s', kbTrack, ...
                kb_okno(kbMtr.OS <= kbSpec.OS), kb_okno(kbMtr.ts <= kbSpec.ts), ...
                kb_okno(abs(kbMtr.ess) <= kbSpec.ess), kb_okno(kbUmax < kbSpec.uMax));
kbStop = any(cellfun(@(x) ~isempty(x) && max(abs(x)) > kbXstop, kbX));

% Kalman filter: estimate vs measure. xhat = [v1 v2 v3 x1 x2 x3]; the velocity is compared with the
% backward difference of the encoder (noisy: one count / Ts = 0.45 mm/s).
kbVd    = cellfun(@kb_diff, kbT, kbX, 'UniformOutput', false);
kbEstX  = NaN(1, kbNc);  kbEstV = NaN(1, kbNc);            % RMS [m] and [m/s]
if kbHasXh
    for kbJ = 1:kbNc
        kbEstX(kbJ) = kb_rms(kbT{kbJ}, kbX{kbJ},  kbTh, kbXh(:, kbNc+kbJ));
        kbEstV(kbJ) = kb_rms(kbT{kbJ}, kbVd{kbJ}, kbTh, kbXh(:, kbJ));
    end
end

fprintf('\n                 OS [%%]   ts%.0f%% [s]   ess [mm]\n', kbBand*100);
for kbJ = 1:kbNc
    if kbJ == kbTrack, kbS = ' (tracked)'; else, kbS = ''; end
    fprintf('x%d bench      %8.1f %10.2f %10.3f%s\n', kbJ, kbMb{kbJ}.OS, kbMb{kbJ}.ts, kbMb{kbJ}.ess*1e3, kbS);
    if kbHasVM
        fprintf('x%d VM         %8.1f %10.2f %10.3f\n', kbJ, kbMv{kbJ}.OS, kbMv{kbJ}.ts, kbMv{kbJ}.ess*1e3);
    end
    if ~isempty(kbXi{kbJ})
        fprintf('x%d ideal      %8.1f %10.2f %10.3f\n', kbJ, kbMi{kbJ}.OS, kbMi{kbJ}.ts, kbMi{kbJ}.ess*1e3);
    end
end
fprintf('max|u|: bench %.3f', kbUmax);
if kbHasVM, fprintf(', VM %.3f', kbUmaxV); end
fprintf(' | %d bench samples in saturation\n', kbNsat);
if kbHasVM
    fprintf('RMS(bench - VM):');
    for kbJ = 1:kbNc, fprintf(' x%d %.3f mm', kbJ, kbRmsVM(kbJ)*1e3); end
    fprintf('\n');
end
if kbHasXh
    fprintf('KBF, RMS(measured - estimated):');
    for kbJ = 1:kbNc, fprintf(' x%d %.4f mm', kbJ, kbEstX(kbJ)*1e3); end
    for kbJ = 1:kbNc, fprintf(', v%d %.2f mm/s', kbJ, kbEstV(kbJ)*1e3); end
    fprintf('\n');
end
fprintf('Specs (bench): %s\n', kbChk);
if kbStop, fprintf('WARNING: a carriage got close to the travel stops.\n'); end

%% 5) Test number, note, files
if isempty(kbOld)
    kbN = kb_nextnum(kbOutDir, kbTag);
    kbDay  = char(datetime('now', 'Format', 'yyyy-MM-dd'));
    kbBase = sprintf('%s_r%02d_%s', kbTag, kbN, kbDay);
    while isfile(fullfile(kbOutDir, [kbBase '.mat']))           % never overwrite
        kbN = kbN + 1;  kbBase = sprintf('%s_r%02d_%s', kbTag, kbN, kbDay);
    end
    kbDate = string(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
    kbNote = input(sprintf('Test %d - note (Enter = none): ', kbN), 's');
else
    [~, kbBase] = fileparts(kbReload);  kbBase = [kbBase '_re'];
    kbN = NaN;  kbDate = string(kbOld.prova.date);
    kbNote = '';  try, kbNote = kbOld.prova.note; catch, end
end

%% 6) Plots, one window per plot
% Saved as <name>_x1, _x2, _x3, _u, _full, _kbf_x1.._x3, _kbf_v1.._v3 (.png)
kbXl = [0, min(kbTplot, kbTend)];
cB = [0 0.35 0.85];  cV = [0.9 0.3 0];  cG = [0.6 0.6 0.6];  cI = [0.85 0.1 0.1];  cK = [0 0.6 0];
cC = {[0 0.35 0.85], [0 0.6 0], [0.55 0.2 0.7]};            % carriage 1, 2, 3 in the whole-record plot
if isnan(kbN), kbTit = kbBase; else, kbTit = sprintf('Test %d', kbN); end
kbTit = [kbTit ' - ' kbConf];
if isempty(kbNote), kbSub = ''; else, kbSub = ['Note: ' kbNote]; end

% --- Figures 1-3: position of each carriage, bench vs ideal model vs virtual bench ---
for kbJ = 1:kbNc
    if isempty(kbX{kbJ}) && isempty(kbXv{kbJ}), continue; end
    kbFg = kb_fig(sprintf('%s - x%d', kbBase, kbJ));
    kbLg = {};
    if ~isempty(kbX{kbJ})
        plot(kbT{kbJ}, kbX{kbJ}*1e3, '-', 'Color', cB, 'LineWidth', 1.8);
        kbLg{end+1} = sprintf('bench (OS %.1f %%, t_s %.2f s)', kbMb{kbJ}.OS, kbMb{kbJ}.ts);
    end
    if ~isempty(kbXi{kbJ})
        plot(kbTi, kbXi{kbJ}*1e3, '-', 'Color', cI, 'LineWidth', 1.4);
        kbLg{end+1} = sprintf('ideal model (OS %.1f %%, t_s %.2f s)', kbMi{kbJ}.OS, kbMi{kbJ}.ts);
    end
    if kbHasVM && ~isempty(kbXv{kbJ})
        plot(kbTv{kbJ}, kbXv{kbJ}*1e3, '--', 'Color', cV, 'LineWidth', 1.6);
        kbLg{end+1} = sprintf('virtual bench (OS %.1f %%, t_s %.2f s)', kbMv{kbJ}.OS, kbMv{kbJ}.ts);
    end
    yline(kbRef*1e3, 'k--', 'HandleVisibility', 'off');
    if kbJ == kbTrack
        yline(kbRef*1e3*[1-kbBand, 1+kbBand], 'k:', 'HandleVisibility', 'off');
        kbS = ' (tracked)';
    else
        kbS = '';
    end
    legend(kbLg, 'Location', 'southeast');
    xlabel('t [s]');  ylabel(sprintf('x_%d [mm]', kbJ));  xlim(kbXl);
    kbHd = sprintf('%s - Carriage %d%s - reference %.0f mm', kbTit, kbJ, kbS, kbRef*1e3);
    if kbHasVM, kbHd = sprintf('%s - RMS(bench-VM) = %.2f mm', kbHd, kbRmsVM(kbJ)*1e3); end
    title({kbHd, kbSub}, 'Interpreter', 'none');
    exportgraphics(kbFg, fullfile(kbOutDir, sprintf('%s_x%d.png', kbBase, kbJ)), 'Resolution', 150);
end

% --- Figure 4: control command ---
kbFg = kb_fig([kbBase ' - u']);
stairs(kbTu, kbU, '-', 'Color', cB, 'LineWidth', 1.3);
kbLg = {sprintf('bench (max |u| %.3f)', kbUmax)};
if ~isempty(kbUi)
    stairs(kbTi, kbUi, '-', 'Color', cI, 'LineWidth', 1.1);
    kbLg{end+1} = sprintf('ideal model (max |u| %.3f)', max(abs(kbUi)));
end
if kbHasVM && ~isempty(kbUv)
    stairs(kbTvu, kbUv, '--', 'Color', cV, 'LineWidth', 1.2);
    kbLg{end+1} = sprintf('virtual bench (max |u| %.3f)', kbUmaxV);
end
yline(kbUsat*[-1 1], 'r:', 'HandleVisibility', 'off');
legend(kbLg, 'Location', 'northeast');
xlabel('t [s]');  ylabel('u [-]');  xlim(kbXl);
title({sprintf('%s - Command u (motor voltage = 24 V * u) - %d bench samples in saturation', ...
               kbTit, kbNsat), kbSub}, 'Interpreter', 'none');
exportgraphics(kbFg, fullfile(kbOutDir, [kbBase '_u.png']), 'Resolution', 150);

% --- Figure 5: whole record ---
kbFg = kb_fig([kbBase ' - whole record']);
kbLg = {};
for kbJ = 1:kbNc
    if isempty(kbX{kbJ}), continue; end
    if kbJ == kbTrack, kbW = 1.4; else, kbW = 0.9; end
    plot(kbT{kbJ}, kbX{kbJ}*1e3, '-', 'Color', cC{kbJ}, 'LineWidth', kbW);
    kbLg{end+1} = sprintf('x_%d bench', kbJ);
end
if kbHasVM && ~isempty(kbXv{kbTrack})
    plot(kbTv{kbTrack}, kbXv{kbTrack}*1e3, '--', 'Color', cV, 'LineWidth', 1.0);
    kbLg{end+1} = sprintf('x_%d virtual bench', kbTrack);
end
yline(kbRef*1e3, 'k--', 'HandleVisibility', 'off');
legend(kbLg, 'Location', 'southeast');
xlabel('t [s]');  ylabel('x [mm]');  xlim([0 kbTend]);
title({sprintf('%s - Whole record', kbTit), kbSub}, 'Interpreter', 'none');
exportgraphics(kbFg, fullfile(kbOutDir, [kbBase '_full.png']), 'Resolution', 150);

% --- Figures 6-11: Kalman filter, measured vs estimated position and estimated velocity ---
if kbHasXh
    for kbJ = 1:kbNc
        if isempty(kbX{kbJ}), continue; end
        kbFg = kb_fig(sprintf('%s - KBF x%d', kbBase, kbJ));
        plot(kbT{kbJ}, kbX{kbJ}*1e3, '-', 'Color', cB, 'LineWidth', 1.8);
        plot(kbTh, kbXh(:, kbNc+kbJ)*1e3, '--', 'Color', cK, 'LineWidth', 1.6);
        legend({'measured (encoder)', 'KBF estimate'}, 'Location', 'southeast');
        xlabel('t [s]');  ylabel(sprintf('x_%d [mm]', kbJ));  xlim(kbXl);
        title({sprintf('%s - Carriage %d, measured vs estimated - RMS = %.4f mm', ...
                       kbTit, kbJ, kbEstX(kbJ)*1e3), kbSub}, 'Interpreter', 'none');
        exportgraphics(kbFg, fullfile(kbOutDir, sprintf('%s_kbf_x%d.png', kbBase, kbJ)), 'Resolution', 150);
    end
    for kbJ = 1:kbNc
        kbFg = kb_fig(sprintf('%s - KBF v%d', kbBase, kbJ));
        kbLg = {};
        if ~isempty(kbVd{kbJ})
            plot(kbT{kbJ}, kbVd{kbJ}*1e3, '-', 'Color', cG, 'LineWidth', 0.8);
            kbLg{end+1} = 'backward difference of the encoder';
        end
        plot(kbTh, kbXh(:, kbJ)*1e3, '-', 'Color', cK, 'LineWidth', 1.6);
        kbLg{end+1} = 'KBF estimate';
        legend(kbLg, 'Location', 'northeast');
        xlabel('t [s]');  ylabel(sprintf('v_%d [mm/s]', kbJ));  xlim(kbXl);
        title({sprintf('%s - Velocity of carriage %d - RMS(difference - estimate) = %.2f mm/s', ...
                       kbTit, kbJ, kbEstV(kbJ)*1e3), kbSub}, 'Interpreter', 'none');
        exportgraphics(kbFg, fullfile(kbOutDir, sprintf('%s_kbf_v%d.png', kbBase, kbJ)), 'Resolution', 150);
    end
end

% --- Disturbance estimates f_hat (forces missing from the model: friction, dead zone) ---
if ~isempty(kbFh)
    kbFg = kb_fig([kbBase ' - f_hat']);
    plot(kbTf, kbFh, 'LineWidth', 1.3);
    yline(0, 'k:', 'HandleVisibility', 'off');
    xlabel('t [s]');  ylabel('f_{hat} [N]');
    legend(arrayfun(@(j) sprintf('f_{%d,hat} (carriage %d)', j, j), 1:size(kbFh, 2), 'UniformOutput', false), 'Location', 'best');
    title(sprintf('%s - estimated disturbance forces', kbBase), 'Interpreter', 'none');
    exportgraphics(kbFg, fullfile(kbOutDir, [kbBase '_fhat.png']), 'Resolution', 150);
end

%% 7) Save data and register row (new tests only)
if isempty(kbOld)
    prova = struct('number', kbN, 'date', kbDate, 'type', 'step', 'configuration', kbConf, ...
                   'n_carriages', kbNc, 'tracked_carriage', kbTrack, 'model_bench', kbRealMdl, ...
                   'model_vm', kbVMMdl, 'reference_m', kbRef, 'u_sat', kbUsat, 'integrator_limit', kbILim, ...
                   'K_ff', kbKff, 'K_aug', kbKstr, 'K_aug_num', kbKaug, 'settling_band', kbBand, ...
                   'rms_vm_m', kbRmsVM, 'u_max', kbUmax, 'u_max_vm', kbUmaxV, 'n_saturated', kbNsat, ...
                   'kbf_rms_x_m', kbEstX, 'kbf_rms_v_m_s', kbEstV, 'motion_onset_s', kbTon, ...
                   'spec_check', kbChk, 'near_stops', kbStop, 'note', kbNote, 'kbf_input_delay', kbIdUD);
    for kbJ = 1:kbNc
        prova.(sprintf('bench_x%d', kbJ)) = kbMb{kbJ};
        prova.(sprintf('vm_x%d', kbJ))    = kbMv{kbJ};
        prova.(sprintf('ideal_x%d', kbJ)) = kbMi{kbJ};
    end
    kbW = {'dV1Max', 'dV2Max', 'dV3Max', 'dX1Max', 'dX2Max', 'dX3Max', 'dIntMax', 'dUMax'};   % LQR weights
    prova.weights = struct();
    for kbI = 1:numel(kbW)
        if exist(kbW{kbI}, 'var'), prova.weights.(kbW{kbI}) = eval(kbW{kbI}); end
    end
    kbW = {'A_kbf_d', 'B_kbf_d', 'C_kbf_d', 'Ko', 'Qk', 'Rk', 'dF', 'sigmaF', 'nDist', 'K_dist', 'useDistComp', 'Ad', 'Bd', 'Ed'};   % Kalman filter
    prova.kbf = struct();
    for kbI = 1:numel(kbW)
        if exist(kbW{kbI}, 'var'), prova.kbf.(kbW{kbI}) = eval(kbW{kbI}); end
    end
    dati    = struct('t_u', kbTu,  'u', kbU,  't_xh', kbTh,  'xh', kbXh,  't_fh', kbTf,  'fh', kbFh);
    dati_vm = struct('t_u', kbTvu, 'u', kbUv, 't_xh', kbTvh, 'xh', kbXvh);
    dati_id = struct('t', kbTi, 'u', kbUi);                                % ideal model (linear LQG)
    for kbJ = 1:kbNc
        dati.(sprintf('t_x%d', kbJ))    = kbT{kbJ};   dati.(sprintf('x%d', kbJ))    = kbX{kbJ};
        dati_vm.(sprintf('t_x%d', kbJ)) = kbTv{kbJ};  dati_vm.(sprintf('x%d', kbJ)) = kbXv{kbJ};
        dati_id.(sprintf('x%d', kbJ))   = kbXi{kbJ};
    end
    kbFile = fullfile(kbOutDir, [kbBase '.mat']);
    save(kbFile, 'prova', 'dati', 'dati_vm', 'dati_id');
    if ~isempty(kbOut), kbS2.out = kbOut;  save(kbFile, '-struct', 'kbS2', '-append'); end

    kbC = {'N', kbN; 'DateTime', kbDate; 'File', string([kbBase '.mat']); 'Tracked', kbTrack; ...
           'Ref_mm', kbRef*1e3; 'uSat', kbUsat; 'IntLimit', kbILim; 'K_ff', kbKff; 'K_aug', string(kbKstr)};
    for kbJ = 1:kbNc
        kbC = [kbC; {sprintf('OS%d_bench', kbJ), kbMb{kbJ}.OS; sprintf('ts%d_bench', kbJ), kbMb{kbJ}.ts; ...
                     sprintf('ess%d_bench_mm', kbJ), kbMb{kbJ}.ess*1e3}]; %#ok<AGROW>
    end
    if kbHasVM
        for kbJ = 1:kbNc
            kbC = [kbC; {sprintf('OS%d_VM', kbJ), kbMv{kbJ}.OS; sprintf('ts%d_VM', kbJ), kbMv{kbJ}.ts; ...
                         sprintf('RMS%d_bench_VM_mm', kbJ), kbRmsVM(kbJ)*1e3}]; %#ok<AGROW>
        end
        kbC = [kbC; {'uMax_bench', kbUmax; 'uMax_VM', kbUmaxV}];
    else
        kbC = [kbC; {'uMax_bench', kbUmax}];
    end
    kbC = [kbC; {'nSat', kbNsat}];
    for kbJ = 1:kbNc, kbC = [kbC; {sprintf('KBF_x%d_rms_mm', kbJ), kbEstX(kbJ)*1e3}]; end %#ok<AGROW>
    for kbJ = 1:kbNc, kbC = [kbC; {sprintf('KBF_v%d_rms_mm_s', kbJ), kbEstV(kbJ)*1e3}]; end %#ok<AGROW>
    kbC = [kbC; {'Specs', string(kbChk); 'NearStops', kbStop; 'Note', string(kbNote)}];
    kbRow = cell2table(kbC(:, 2).', 'VariableNames', kbC(:, 1).');
    kb_append(kbRow, kbReg, fullfile(kbOutDir, [kbRegName '_backup.csv']));
    fprintf('\nSaved: %s.mat, plots %s_*.png and row %d of %s.xlsx\n', kbBase, kbBase, kbN, kbRegName);
else
    fprintf('\nSaved: plots %s_*.png (re-processed test, data file and register not changed)\n', kbBase);
end

%% Local functions
function [t, y] = kb_get(v, tout)
% Scalar logged signal: timeseries, Structure With Time or Array (time from tout).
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

function [t, Y] = kb_getm(v, tout, n)
% Vector logged signal (KBF estimate, n components): returns N x n, one row per sample.
t = [];  Y = [];
if isempty(v), return; end
if isa(v, 'timeseries')
    t = v.Time;  Y = v.Data;
elseif isstruct(v) && isfield(v, 'time')
    t = v.time;  Y = v.signals(1).values;
elseif isnumeric(v) && ~isempty(tout)
    t = tout;  Y = v;
else
    return
end
t = double(t(:));  Y = double(Y);
if ndims(Y) == 3, Y = reshape(permute(Y, [3 1 2]), size(Y, 3), []); end   % n x 1 x N -> N x n
if size(Y, 1) ~= numel(t) && size(Y, 2) == numel(t), Y = Y.'; end
if size(Y, 1) ~= numel(t) || size(Y, 2) < n, t = [];  Y = []; end
end

function [t, Y, U] = kb_ideal(Ad, Bd, Akf, Bkf, Kpp, Ki, Kff, r, usat, ilim, itr, ud, Ts, tend, Kd)
% Linear discrete LQG loop, sample by sample, as in the Simulink models.
% State [v1..vN; x1..xN]; measured positions y = [x1..xN]; KBF input [u; y].
ns = size(Ad, 1);  nc = ns/2;
Ci = [zeros(nc), eye(nc)];
if isnan(Kff), Kff = 1/(Ci(itr, :)*((eye(ns) - Ad)\Bd)); end
if isnan(ilim), ilim = Inf; end
N  = floor(tend/Ts + 1e-9) + 1;
if nargin < 15, Kd = 0; end
nf = size(Akf, 1);                                       % 6 states, or 6 + disturbance states
x  = zeros(ns, 1);  xh = zeros(nf, 1);  xi = 0;  up = 0;
Y  = zeros(N, nc);  U = zeros(N, 1);
for k = 1:N
    y  = Ci*x;                                           % measured positions
    u  = Kff*r + xi - Kpp(:).'*xh(1:ns);                 % Sum1: K_ff*r + integrator - K_pp*xhat
    if nf > ns, u = u + Kd(:).'*xh(ns+1:end); end        % + K_dist*f_hat (4th input of Sum1)
    u  = min(max(u, -usat), usat);                       % Saturation
    Y(k, :) = y.';  U(k) = u;
    if ud, uf = up; else, uf = u; end                    % u seen by the KBF
    xh = Akf*xh + Bkf*[uf; y];                           % KBF (Discrete State-Space, D = 0)
    xi = min(max(xi + Ts*Ki*(r - y(itr)), -ilim), ilim); % Ki + Discrete-Time Integrator (forward Euler)
    x  = Ad*x + Bd*u;                                    % linear plant, ZOH
    up = u;
end
t = (0:N-1).'*Ts;
end

function [ref, usat, ilim] = kb_params(mdl)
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

function kb_enc_check(mdl, nc)
% Warns if the counts -> m gain of a carriage (top level, count2M<j>) is not the inverse of the
% m -> counts gain inside the virtual bench (Banchetto Virtuale/Gain, Gain1, Gain2): the VM position of
% that carriage would be scaled (and, for the tracked one, the integral action would settle on a wrong value).
g = {'Gain', 'Gain1', 'Gain2'};
for j = 1:min(nc, numel(g))
    try
        a = evalin('base', get_param(sprintf('%s/count2M%d', mdl, j), 'Gain'));
        b = evalin('base', get_param(sprintf('%s/Banchetto Virtuale/%s', mdl, g{j}), 'Gain'));
        if abs(a*b - 1) > 1e-6
            warning(['Virtual bench %s, carriage %d: count2M%d = %s but the virtual encoder gain is %s ' ...
                     '(product %.5f instead of 1): x%d of the VM is scaled by %+.2f %%. Use the same ' ...
                     'counts/m in both blocks.'], mdl, j, j, get_param(sprintf('%s/count2M%d', mdl, j), 'Gain'), ...
                    get_param(sprintf('%s/Banchetto Virtuale/%s', mdl, g{j}), 'Gain'), a*b, j, (a*b - 1)*100);
        end
    catch
    end
end
end

function c = kb_sine_on(mdl)
% True if a Sine Wave block at the top level of the model is connected.
c = false;
b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Sin');
for q = 1:numel(b)
    ph = get_param(b{q}, 'PortHandles');
    if get_param(ph.Outport(1), 'Line') ~= -1, c = true; return; end
end
end

function n = kb_nextnum(folder, tag)
% Next test number: 1 + the highest rNN among the saved files with this tag.
n = 1;
f = dir(fullfile(folder, [tag '_r*.mat']));
for k = 1:numel(f)
    tk = regexp(f(k).name, '_r(\d+)_', 'tokens', 'once');
    if ~isempty(tk), n = max(n, str2double(tk{1}) + 1); end
end
end

function m = kb_metrics(t, x, r, band)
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

function e = kb_rms(t1, x1, t2, x2)
% RMS of the difference between two records on their common time span (x2 interpolated on t1).
e = NaN;
if isempty(x1) || isempty(x2), return; end
[t2, iu] = unique(t2);  x2 = x2(iu);
sel = t1 >= t2(1) & t1 <= t2(end);
if ~any(sel), return; end
e = sqrt(mean((x1(sel) - interp1(t2, x2, t1(sel))).^2));
end

function v = kb_diff(t, x)
% Backward difference (as the Discrete Derivative of the controller), first sample = 0.
v = [];
if numel(x) < 2, return; end
v = [0; diff(x(:))./diff(t(:))];
end

function f = kb_fig(name)
f = figure('Name', name, 'Color', 'w');
hold on;  grid on;  box on;
end

function kb_append(row, file, backup)
% Append one row to the Excel register (backup CSV if the file is locked, e.g. open in Excel).
try
    if isfile(file), writetable(row, file, 'WriteMode', 'append'); else, writetable(row, file); end
catch err
    if isfile(backup), writetable(row, backup, 'WriteMode', 'append'); else, writetable(row, backup); end
    warning('%s not written (%s). Is it open in Excel? Row saved in %s.', file, err.message, backup);
end
end

function d = kb_kbf_ud(mdl)
% True if a Unit Delay at the top level of the model feeds the KBF subsystem (u delayed by one sample).
d = false;
b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'UnitDelay');
for q = 1:numel(b)
    ph = get_param(b{q}, 'PortHandles');
    ln = get_param(ph.Outport(1), 'Line');
    if ln ~= -1
        dst = get_param(ln, 'DstBlockHandle');
        if any(contains(get_param(dst, 'Name'), 'KBF')), d = true; return; end
    end
end
end

function s = kb_okno(c)
if c, s = 'OK'; else, s = 'NO'; end
end
