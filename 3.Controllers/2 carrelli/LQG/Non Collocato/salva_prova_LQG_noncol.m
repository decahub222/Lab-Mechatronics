%% salva_prova_KBF_noncol - log of an LQR + Kalman filter STEP bench test, NON-COLLOCATED version
% LAB Mechatronics - Linear Masses - 2 masses, LQR with integral action + discrete Kalman filter (KBF),
% integral action on x2, K_ff from the workspace. Tracked carriage: x2.
% STEP tests only (Constant reference). Sine tests: salva_prova_seno_KBF_noncol.m.
% Other configuration: salva_prova_KBF_col.m.
%
% BEFORE THE FIRST USE (once, in Simulink)
%   In LQR_NonCollocatoKBF_Real.slx AND LQR_NonCollocato_VM.slx add a To Workspace block on the output of
%   the KBF subsystem (the line KBF -> Gain -K_pp):
%       Variable name 'xhat_log', Save format 'Timeseries', Sample time -1.
%   The KBF output is the one-step predicted state  xhat = [v1; v2; x1; x2]  (C = eye(4), D = 0).
%   Without it the script still works, but it saves and plots only x1, x2, u.
%
% HOW TO USE (new test)
%   1. Run the design script LQR_NonCollocatoKBF.m (K_pp, K_i, A_kbf_d, B_kbf_d, Ko, ... in the workspace).
%   2. Run the test at the bench with LQR_NonCollocatoKBF_Real, then press STOP
%      (the To Workspace data arrive at Stop).
%   3. Run this script. It:
%      a) reads x1_log, x2_log, u_log, xhat_log from "out" or from the workspace;
%      b) simulates the virtual bench LQR_NonCollocato_VM with the same gains, KBF, reference and duration,
%         and the ideal model (linear discrete LQG, section 3b);
%      c) computes OS, settling time, steady-state error of x1 and x2, max |u|, RMS bench - VM,
%         and for the KBF the RMS of measured - estimated position and velocity of both carriages;
%      d) shows the plots in separate windows (x1, x2, u, whole record, KBF x1, KBF x2, KBF v1,
%         KBF v2) and saves everything in Prove_laboratorio: LQRnoncol_KBF_rNN_<date>.mat, one .png
%         per plot and one row in registro_prove_KBF_noncol.xlsx.
%   Do not change the design script or the models between the test and this script.
%
% RE-PROCESS AN OLD TEST
%   kbReload = name of a .mat saved earlier by this script: data, gains and KBF matrices from the
%   file, the VM and the ideal model are simulated again; the plots are redrawn as <old name>_re_*.png (.mat and register not changed).

%% Settings
kbReload     = '';                                % '' = new test; or name of a .mat in Prove_laboratorio
kbRealMdl    = 'LQR_NonCollocatoKBF_Real';        % bench model
kbVMMdl      = 'LQR_NonCollocato_VM';             % virtual bench model ('' = no comparison)
kbDesign     = 'LQR_NonCollocatoKBF';             % design script
kbSineScript = 'salva_prova_seno_KBF_noncol';     % script for the sine tests
kbConf       = 'LQR + KBF non-collocated';        % shown in the plot titles
kbTrack      = 2;                                 % tracked carriage (integral action on x2)
kbNames      = struct('x1', 'x1_log', 'x2', 'x2_log', 'u', 'u_log', 'xh', 'xhat_log');   % To Workspace names
kbSpec       = struct('OS', 10, 'ts', 0.5, 'ess', 0.1e-3, 'uMax', 0.5);% group specs, on x2
kbBand       = 0.02;                              % settling band for ts (0.02 = 2 %, 0.05 = 5 %)
kbTplot      = 10;                                % [s] window shown in the zoomed plots
kbXstop      = 0.029;                             % [m] close to the travel stops (check)
kbTag        = 'LQRnoncol_KBF';                   % prefix of the saved files
kbRegName    = 'registro_prove_KBF_noncol';       % Excel register (in Prove_laboratorio)

%% 0) Folders
kbDir = fileparts(mfilename('fullpath'));
if isempty(kbDir), kbDir = pwd; end
kbOutDir = fullfile(kbDir, 'Prove_laboratorio');
if ~isfolder(kbOutDir), mkdir(kbOutDir); end
kbReg   = fullfile(kbOutDir, [kbRegName '.xlsx']);
kbHasVM = ~isempty(kbVMMdl);

%% 1) Bench data
kbOut = [];  kbSrc = '';  kbOld = [];  kbTout = [];
if ~isempty(kbReload)
    kbFileOld = kbReload;
    if ~isfile(kbFileOld), kbFileOld = fullfile(kbOutDir, kbReload); end
    kbOld = load(kbFileOld);
    kbT1 = kbOld.dati.t_x1;  kbX1 = kbOld.dati.x1;
    kbT2 = kbOld.dati.t_x2;  kbX2 = kbOld.dati.x2;
    kbTu = kbOld.dati.t_u;   kbU  = kbOld.dati.u;
    kbTh = kbOld.dati.t_xh;  kbXh = kbOld.dati.xh;
    kbSrc = ['file ' kbReload];
else
    kbRaw = struct();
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
                    kbMode, char(out.SimulationMetadata.TimingInfo.WallClockTimestampStart), kbNames.x1);
        end
    end
    if kbUseOut
        if ~any(strcmp(out.who, kbNames.x1))
            error('"out" does not contain "%s". Variables in out: %s', kbNames.x1, strjoin(out.who, ', '));
        end
        kbOut = out;  kbSrc = 'out';
        try, kbTout = kbOut.tout; catch, end
        for kbF = fieldnames(kbNames)'
            kbNm = kbNames.(kbF{1});
            if any(strcmp(kbOut.who, kbNm)), kbRaw.(kbF{1}) = kbOut.get(kbNm); else, kbRaw.(kbF{1}) = []; end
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
        for kbF = fieldnames(kbNames)'
            kbNm = kbNames.(kbF{1});
            if exist(kbNm, 'var'), kbRaw.(kbF{1}) = eval(kbNm); else, kbRaw.(kbF{1}) = []; end
        end
    end
    [kbT1, kbX1] = kb_get(kbRaw.x1, kbTout);
    [kbT2, kbX2] = kb_get(kbRaw.x2, kbTout);
    [kbTu, kbU]  = kb_get(kbRaw.u,  kbTout);
    [kbTh, kbXh] = kb_getm(kbRaw.xh, kbTout);
end
if isempty(kbX1) || isempty(kbU)
    error(['Bench data not found (%s, %s). Press Stop at the bench first, and check the ' ...
           'Variable name of the To Workspace blocks (kbNames).'], kbNames.x1, kbNames.u);
end
kbHasX2 = ~isempty(kbX2);
kbHasXh = ~isempty(kbXh);
if ~kbHasXh
    warning(['"%s" not found: KBF estimates not saved. Add a To Workspace "%s" (Timeseries) on the ' ...
             'output of the KBF subsystem (see the header of this script).'], kbNames.xh, kbNames.xh);
end
fprintf('Bench data read from: %s (%.1f s of record)\n', kbSrc, kbT1(end));

%% 2) Parameters of the test (from the bench model) and gains
kbRef = NaN;  kbUsat = NaN;  kbILim = NaN;  kbKff = NaN;
if ~bdIsLoaded(kbRealMdl), load_system(fullfile(kbDir, [kbRealMdl '.slx'])); end
if isempty(kbReload) && kb_sine_on(kbRealMdl)
    error('The Sine Wave is connected in %s: this is a sine test, use %s.m.', kbRealMdl, kbSineScript);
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
kbTb = {kbT1, kbT2};  kbXb = {kbX1, kbX2};                 % bench positions, carriage 1 and 2
kbTtr = kbTb{kbTrack};  kbXtr = kbXb{kbTrack};             % tracked carriage
if isempty(kbXtr), error('No data of the tracked carriage x%d.', kbTrack); end
if isnan(kbRef)
    kbRef = round(mean(kbXtr(kbTtr >= kbTtr(end) - 0.5))*1e3)/1e3;
    warning('Reference not found in the model: assumed %.1f mm.', kbRef*1e3);
end
if isnan(kbUsat), kbUsat = 0.5; end

% Gains and KBF matrices used in the test (the models read K_pp, K_i, A_kbf_d, B_kbf_d)
kbVars = {'K_pp', 'K_i', 'A_kbf_d', 'B_kbf_d'};
kbBak  = struct();
if ~isempty(kbOld)                               % re-process: put the saved ones in the workspace
    for kbI = 1:numel(kbVars)
        if exist(kbVars{kbI}, 'var'), kbBak.(kbVars{kbI}) = eval(kbVars{kbI}); end
    end
    kbKaug = kbOld.prova.K_aug_num;
    K_pp = kbKaug(1:4);  K_i = -kbKaug(5);
    if isfield(kbOld.prova, 'kbf') && isfield(kbOld.prova.kbf, 'A_kbf_d')
        A_kbf_d = kbOld.prova.kbf.A_kbf_d;  B_kbf_d = kbOld.prova.kbf.B_kbf_d;
    end
else
    if ~exist('K_pp', 'var') || ~exist('K_i', 'var') || ~exist('A_kbf_d', 'var')
        error('K_pp, K_i or A_kbf_d not in the workspace: run %s.m first.', kbDesign);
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
if max(abs(kbX1)) == 0 && (~kbHasX2 || max(abs(kbX2)) == 0)
    warning(['The encoders read ZERO for the whole record (x1 = x2 = 0) while max|u| = %.3f: the carriages did not ' ...
             'move or were not measured. Check the enable switch / motor power, the reset switch (must be 0) ' ...
             'and the encoder cables. This test is not valid.'], max(abs(kbU)));
end

%% 3) Virtual bench simulation (same gains, KBF, reference and duration)
kbTend = kbT1(end);
kbTv1 = [];  kbXv1 = [];  kbTv2 = [];  kbXv2 = [];  kbTvu = [];  kbUv = [];  kbTvh = [];  kbXvh = [];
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
    fprintf('Simulating %s for %.1f s...\n', kbVMMdl, kbTend);
    kbVM = sim(kbVMMdl, 'StopTime', num2str(kbTend, '%.4f'), 'ReturnWorkspaceOutputs', 'on');
    kbTv = [];  try, kbTv = kbVM.tout; catch, end
    [kbTv1, kbXv1] = kb_get(kbVM.get(kbNames.x1), kbTv);
    [kbTv2, kbXv2] = kb_get(kbVM.get(kbNames.x2), kbTv);
    [kbTvu, kbUv]  = kb_get(kbVM.get(kbNames.u),  kbTv);
    if any(strcmp(kbVM.who, kbNames.xh)), [kbTvh, kbXvh] = kb_getm(kbVM.get(kbNames.xh), kbTv); end
end
%% 3b) Ideal model: linear discrete LQG
% Same controller as the bench model (K_pp on the KBF estimate, K_i + Discrete-Time Integrator, K_ff,
% saturation, KBF with or without the Unit Delay on u, read from the bench model) and same sampling
% Ts = 0.01 s, on the LINEAR plant Ad, Bd of the design script (c2d ZOH): no Coulomb friction, no encoder
% quantization, no actuation delay. Bench vs ideal = effect of the non-ideal physics.
kbTi = [];  kbXi1 = [];  kbXi2 = [];  kbUi = [];
kbIdUD = true;                                   % the models up to 04/11 had the Unit Delay on the KBF input u
if isempty(kbOld)
    try, kbIdUD = kb_kbf_ud(kbRealMdl); catch, end
elseif isfield(kbOld.prova, 'kbf_input_delay')
    kbIdUD = kbOld.prova.kbf_input_delay;
end
kbAdI = [];  kbBdI = [];
if ~isempty(kbOld) && isfield(kbOld.prova, 'kbf') && isfield(kbOld.prova.kbf, 'Ad')
    kbAdI = kbOld.prova.kbf.Ad;  kbBdI = kbOld.prova.kbf.Bd;
elseif exist('Ad', 'var') && exist('Bd', 'var')
    kbAdI = Ad;  kbBdI = Bd;
end
if isempty(kbAdI) || isnan(kbRef)
    warning('Ad, Bd (design script) not available: no ideal model.');
else
    kbTs   = 0.01;                               % [s] sample time of the models
    kbNi   = floor(kbTend/kbTs + 1e-9) + 1;
    kbCi   = [0 0 1 0; 0 0 0 1];                 % state [v1; v2; x1; x2] -> positions
    kbKffI = kbKff;
    if isnan(kbKffI), kbKffI = 1/(kbCi(kbTrack, :)*((eye(4) - kbAdI)\kbBdI)); end
    kbIl = kbILim;  if isnan(kbIl), kbIl = Inf; end
    kbx = zeros(4, 1);  kbxh = zeros(4, 1);  kbInt = 0;  kbUp = 0;
    kbYi = zeros(kbNi, 2);  kbUi = zeros(kbNi, 1);
    for kbk = 1:kbNi
        kby = kbCi*kbx;                                              % measured positions
        kbu = kbKffI*kbRef + kbInt - K_pp(:).'*kbxh;                 % Sum1: K_ff*r + integrator - K_pp*xhat
        kbu = min(max(kbu, -kbUsat), kbUsat);                        % Saturation
        kbYi(kbk, :) = kby.';  kbUi(kbk) = kbu;
        if kbIdUD, kbUf = kbUp; else, kbUf = kbu; end                % u seen by the KBF
        kbxh  = A_kbf_d*kbxh + B_kbf_d*[kbUf; kby];                  % KBF (Discrete State-Space, D = 0)
        kbInt = min(max(kbInt + kbTs*K_i*(kbRef - kby(kbTrack)), -kbIl), kbIl);   % Ki + integrator (forward Euler)
        kbx   = kbAdI*kbx + kbBdI*kbu;                               % linear plant, ZOH
        kbUp  = kbu;
    end
    kbTi = (0:kbNi-1).'*kbTs;  kbXi1 = kbYi(:, 1);  kbXi2 = kbYi(:, 2);
    if kbIdUD, kbS = 'u delayed by one sample (Unit Delay)'; else, kbS = 'u not delayed'; end
    fprintf('Ideal model: linear discrete LQG, KBF input %s\n', kbS);
end
kbTib = {kbTi, kbTi};  kbXib = {kbXi1, kbXi2};
kbMib = {kb_metrics(kbTi, kbXi1, kbRef, kbBand), kb_metrics(kbTi, kbXi2, kbRef, kbBand)};

for kbI = fieldnames(kbBak)', eval([kbI{1} ' = kbBak.(kbI{1});']); end   % restore the design values
kbTvb = {kbTv1, kbTv2};  kbXvb = {kbXv1, kbXv2};

%% 4) Results
kbMb  = {kb_metrics(kbT1,  kbX1,  kbRef, kbBand), kb_metrics(kbT2,  kbX2,  kbRef, kbBand)};
kbMvb = {kb_metrics(kbTv1, kbXv1, kbRef, kbBand), kb_metrics(kbTv2, kbXv2, kbRef, kbBand)};
kbMtr = kbMb{kbTrack};
kbUmax = max(abs(kbU));
kbUmaxV = NaN;  if ~isempty(kbUv), kbUmaxV = max(abs(kbUv)); end
kbNsat = sum(abs(kbU) >= kbUsat - 1e-6);
kbRmsVM = [kb_rms(kbT1, kbX1, kbTv1, kbXv1), kb_rms(kbT2, kbX2, kbTv2, kbXv2)];   % [m] bench - VM
kbChk = sprintf('x%d: OS %s | ts %s | ess %s | u %s', kbTrack, ...
                kb_okno(kbMtr.OS <= kbSpec.OS), kb_okno(kbMtr.ts <= kbSpec.ts), ...
                kb_okno(abs(kbMtr.ess) <= kbSpec.ess), kb_okno(kbUmax < kbSpec.uMax));
kbStop = max(abs(kbX1)) > kbXstop || (kbHasX2 && max(abs(kbX2)) > kbXstop);

% Kalman filter: estimate vs measure. xhat = [v1 v2 x1 x2]; the velocity is compared with the
% backward difference of the encoder (noisy: one count / Ts = 0.45 mm/s).
kbVd  = {kb_diff(kbT1, kbX1), kb_diff(kbT2, kbX2)};
kbEst = struct('x1', NaN, 'x2', NaN, 'v1', NaN, 'v2', NaN);       % RMS [m] and [m/s]
if kbHasXh
    kbEst.x1 = kb_rms(kbT1, kbX1, kbTh, kbXh(:, 3));
    kbEst.x2 = kb_rms(kbT2, kbX2, kbTh, kbXh(:, 4));
    kbEst.v1 = kb_rms(kbT1, kbVd{1}, kbTh, kbXh(:, 1));
    kbEst.v2 = kb_rms(kbT2, kbVd{2}, kbTh, kbXh(:, 2));
end

fprintf('\n                 OS [%%]   ts%.0f%% [s]   ess [mm]\n', kbBand*100);
for kbJ = 1:2
    if kbJ == kbTrack, kbS = ' (tracked)'; else, kbS = ''; end
    fprintf('x%d bench      %8.1f %10.2f %10.3f%s\n', kbJ, kbMb{kbJ}.OS, kbMb{kbJ}.ts, kbMb{kbJ}.ess*1e3, kbS);
    if kbHasVM
        fprintf('x%d VM         %8.1f %10.2f %10.3f\n', kbJ, kbMvb{kbJ}.OS, kbMvb{kbJ}.ts, kbMvb{kbJ}.ess*1e3);
    end
    if ~isempty(kbXib{kbJ})
        fprintf('x%d ideal      %8.1f %10.2f %10.3f\n', kbJ, kbMib{kbJ}.OS, kbMib{kbJ}.ts, kbMib{kbJ}.ess*1e3);
    end
end
fprintf('max|u|: bench %.3f', kbUmax);
if kbHasVM, fprintf(', VM %.3f', kbUmaxV); end
fprintf(' | %d bench samples in saturation\n', kbNsat);
if kbHasVM, fprintf('RMS(bench - VM): x1 %.3f mm, x2 %.3f mm\n', kbRmsVM*1e3); end
if kbHasXh
    fprintf('KBF, RMS(measured - estimated): x1 %.4f mm, x2 %.4f mm, v1 %.2f mm/s, v2 %.2f mm/s\n', ...
            kbEst.x1*1e3, kbEst.x2*1e3, kbEst.v1*1e3, kbEst.v2*1e3);
end
fprintf('Specs (bench): %s\n', kbChk);
if kbStop, fprintf('WARNING: a carriage got close to the travel stops.\n'); end

%% 5) Test number, note, files
if isempty(kbOld)
    kbN = kb_nextnum(kbOutDir, kbTag);           % same numbering as the sine tests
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
% Saved as <name>_x1, _x2, _u, _full, _kbf_x1, _kbf_x2, _kbf_v1, _kbf_v2 (.png)
kbXl = [0, min(kbTplot, kbTend)];
cB = [0 0.35 0.85];  cV = [0.9 0.3 0];  cK = [0 0.6 0];  cG = [0.6 0.6 0.6];  cI = [0.85 0.1 0.1];
if isnan(kbN), kbTit = kbBase; else, kbTit = sprintf('Test %d', kbN); end
kbTit = [kbTit ' - ' kbConf];
if isempty(kbNote), kbSub = ''; else, kbSub = ['Note: ' kbNote]; end

% --- Figures 1-2: position of carriage 1 and 2, bench vs ideal model vs virtual bench ---
for kbJ = 1:2
    if isempty(kbXb{kbJ}) && isempty(kbXvb{kbJ}), continue; end
    kbFg = kb_fig(sprintf('%s - x%d', kbBase, kbJ));
    kbLg = {};
    if ~isempty(kbXb{kbJ})
        plot(kbTb{kbJ}, kbXb{kbJ}*1e3, '-', 'Color', cB, 'LineWidth', 1.8);
        kbLg{end+1} = sprintf('bench (OS %.1f %%, t_s %.2f s)', kbMb{kbJ}.OS, kbMb{kbJ}.ts);
    end
    if ~isempty(kbXib{kbJ})
        plot(kbTib{kbJ}, kbXib{kbJ}*1e3, '-', 'Color', cI, 'LineWidth', 1.4);
        kbLg{end+1} = sprintf('ideal model (OS %.1f %%, t_s %.2f s)', kbMib{kbJ}.OS, kbMib{kbJ}.ts);
    end
    if kbHasVM && ~isempty(kbXvb{kbJ})
        plot(kbTvb{kbJ}, kbXvb{kbJ}*1e3, '--', 'Color', cV, 'LineWidth', 1.6);
        kbLg{end+1} = sprintf('virtual bench (OS %.1f %%, t_s %.2f s)', kbMvb{kbJ}.OS, kbMvb{kbJ}.ts);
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

% --- Figure 3: control command ---
kbFg = kb_fig([kbBase ' - u']);
stairs(kbTu, kbU, '-', 'Color', cB, 'LineWidth', 1.3);
kbLg = {sprintf('bench (max |u| %.3f)', kbUmax)};
if ~isempty(kbUi)
    stairs(kbTi, kbUi, '-', 'Color', cI, 'LineWidth', 1.1);
    kbLg{end+1} = sprintf('ideal model (max |u| %.3f)', max(abs(kbUi)));
end
if kbHasVM
    stairs(kbTvu, kbUv, '--', 'Color', cV, 'LineWidth', 1.2);
    kbLg{end+1} = sprintf('virtual bench (max |u| %.3f)', kbUmaxV);
end
yline(kbUsat*[-1 1], 'r:', 'HandleVisibility', 'off');
legend(kbLg, 'Location', 'northeast');
xlabel('t [s]');  ylabel('u [-]');  xlim(kbXl);
title({sprintf('%s - Command u (motor voltage = 24 V * u) - %d bench samples in saturation', ...
               kbTit, kbNsat), kbSub}, 'Interpreter', 'none');
exportgraphics(kbFg, fullfile(kbOutDir, [kbBase '_u.png']), 'Resolution', 150);

% --- Figure 4: whole record ---
kbFg = kb_fig([kbBase ' - whole record']);
plot(kbT1, kbX1*1e3, '-', 'Color', cB, 'LineWidth', 1.1);
kbLg = {'x_1 bench'};
if kbHasX2, plot(kbT2, kbX2*1e3, '-', 'Color', cK, 'LineWidth', 0.9);  kbLg{end+1} = 'x_2 bench'; end
if kbHasVM && ~isempty(kbXvb{kbTrack})
    plot(kbTvb{kbTrack}, kbXvb{kbTrack}*1e3, '--', 'Color', cV, 'LineWidth', 1.0);
    kbLg{end+1} = sprintf('x_%d virtual bench', kbTrack);
end
yline(kbRef*1e3, 'k--', 'HandleVisibility', 'off');
legend(kbLg, 'Location', 'southeast');
xlabel('t [s]');  ylabel('x [mm]');  xlim([0 kbTend]);
title({sprintf('%s - Whole record', kbTit), kbSub}, 'Interpreter', 'none');
exportgraphics(kbFg, fullfile(kbOutDir, [kbBase '_full.png']), 'Resolution', 150);

% --- Figures 5-8: Kalman filter, measured vs estimated position and estimated velocity ---
if kbHasXh
    for kbJ = 1:2
        if isempty(kbXb{kbJ}), continue; end
        kbFg = kb_fig(sprintf('%s - KBF x%d', kbBase, kbJ));
        plot(kbTb{kbJ}, kbXb{kbJ}*1e3, '-', 'Color', cB, 'LineWidth', 1.8);
        plot(kbTh, kbXh(:, 2+kbJ)*1e3, '--', 'Color', cK, 'LineWidth', 1.6);
        legend({'measured (encoder)', 'KBF estimate'}, 'Location', 'southeast');
        xlabel('t [s]');  ylabel(sprintf('x_%d [mm]', kbJ));  xlim(kbXl);
        title({sprintf('%s - Carriage %d, measured vs estimated - RMS = %.4f mm', ...
                       kbTit, kbJ, kbEst.(sprintf('x%d', kbJ))*1e3), kbSub}, 'Interpreter', 'none');
        exportgraphics(kbFg, fullfile(kbOutDir, sprintf('%s_kbf_x%d.png', kbBase, kbJ)), 'Resolution', 150);
    end
    for kbJ = 1:2
        kbFg = kb_fig(sprintf('%s - KBF v%d', kbBase, kbJ));
        kbLg = {};
        if ~isempty(kbVd{kbJ})
            plot(kbTb{kbJ}, kbVd{kbJ}*1e3, '-', 'Color', cG, 'LineWidth', 0.8);
            kbLg{end+1} = 'backward difference of the encoder';
        end
        plot(kbTh, kbXh(:, kbJ)*1e3, '-', 'Color', cK, 'LineWidth', 1.6);
        kbLg{end+1} = 'KBF estimate';
        legend(kbLg, 'Location', 'northeast');
        xlabel('t [s]');  ylabel(sprintf('v_%d [mm/s]', kbJ));  xlim(kbXl);
        title({sprintf('%s - Velocity of carriage %d - RMS(difference - estimate) = %.2f mm/s', ...
                       kbTit, kbJ, kbEst.(sprintf('v%d', kbJ))*1e3), kbSub}, 'Interpreter', 'none');
        exportgraphics(kbFg, fullfile(kbOutDir, sprintf('%s_kbf_v%d.png', kbBase, kbJ)), 'Resolution', 150);
    end
end

%% 7) Save data and register row (new tests only)
if isempty(kbOld)
    prova = struct('number', kbN, 'date', kbDate, 'type', 'step', 'configuration', kbConf, ...
                   'tracked_carriage', kbTrack, 'model_bench', kbRealMdl, 'model_vm', kbVMMdl, ...
                   'reference_m', kbRef, 'u_sat', kbUsat, 'integrator_limit', kbILim, 'K_ff', kbKff, ...
                   'K_aug', kbKstr, 'K_aug_num', kbKaug, 'settling_band', kbBand, ...
                   'bench_x1', kbMb{1}, 'bench_x2', kbMb{2}, 'vm_x1', kbMvb{1}, 'vm_x2', kbMvb{2}, ...
                   'rms_vm_m', kbRmsVM, 'u_max', kbUmax, 'u_max_vm', kbUmaxV, 'n_saturated', kbNsat, ...
                   'kbf_rms', kbEst, 'motion_onset_s', kbTon, 'spec_check', kbChk, ...
                   'near_stops', kbStop, 'note', kbNote, 'kbf_input_delay', kbIdUD, ...
                   'ideal_x1', kbMib{1}, 'ideal_x2', kbMib{2});
    kbW = {'dV1Max', 'dV2Max', 'dX1Max', 'dX2Max', 'dIntMax', 'dUMax'};   % LQR weights
    for kbI = 1:numel(kbW)
        if exist(kbW{kbI}, 'var'), prova.weights.(kbW{kbI}) = eval(kbW{kbI}); end
    end
    kbW = {'A_kbf_d', 'B_kbf_d', 'Ko', 'Qk', 'Rk', 'dF', 'Ad', 'Bd'};      % Kalman filter
    prova.kbf = struct();
    for kbI = 1:numel(kbW)
        if exist(kbW{kbI}, 'var'), prova.kbf.(kbW{kbI}) = eval(kbW{kbI}); end
    end
    dati    = struct('t_x1', kbT1,  'x1', kbX1,  't_x2', kbT2,  'x2', kbX2,  't_u', kbTu,  'u', kbU, ...
                     't_xh', kbTh,  'xh', kbXh);
    dati_vm = struct('t_x1', kbTv1, 'x1', kbXv1, 't_x2', kbTv2, 'x2', kbXv2, 't_u', kbTvu, 'u', kbUv, ...
                     't_xh', kbTvh, 'xh', kbXvh);
    kbFile = fullfile(kbOutDir, [kbBase '.mat']);
    dati_id = struct('t', kbTi, 'x1', kbXi1, 'x2', kbXi2, 'u', kbUi);    % ideal model (linear LQG)
    save(kbFile, 'prova', 'dati', 'dati_vm', 'dati_id');
    if ~isempty(kbOut), kbS2.out = kbOut;  save(kbFile, '-struct', 'kbS2', '-append'); end

    kbRow = table(kbN, kbDate, string([kbBase '.mat']), kbTrack, kbRef*1e3, kbUsat, kbILim, kbKff, ...
                  string(kbKstr), kbMb{1}.OS, kbMb{1}.ts, kbMb{1}.ess*1e3, kbMb{2}.OS, kbMb{2}.ts, ...
                  kbMb{2}.ess*1e3, kbMvb{1}.OS, kbMvb{1}.ts, kbMvb{2}.OS, kbMvb{2}.ts, ...
                  kbRmsVM(1)*1e3, kbRmsVM(2)*1e3, kbUmax, kbUmaxV, kbNsat, ...
                  kbEst.x1*1e3, kbEst.x2*1e3, kbEst.v1*1e3, kbEst.v2*1e3, ...
                  string(kbChk), kbStop, string(kbNote), ...
        'VariableNames', {'N', 'DateTime', 'File', 'Tracked', 'Ref_mm', 'uSat', 'IntLimit', 'K_ff', ...
                          'K_aug', 'OS1_bench', 'ts1_bench', 'ess1_bench_mm', 'OS2_bench', 'ts2_bench', ...
                          'ess2_bench_mm', 'OS1_VM', 'ts1_VM', 'OS2_VM', 'ts2_VM', ...
                          'RMS1_bench_VM_mm', 'RMS2_bench_VM_mm', 'uMax_bench', 'uMax_VM', 'nSat', ...
                          'KBF_x1_rms_mm', 'KBF_x2_rms_mm', 'KBF_v1_rms_mm_s', 'KBF_v2_rms_mm_s', ...
                          'Specs', 'NearStops', 'Note'});
    if ~kbHasVM, kbRow(:, contains(kbRow.Properties.VariableNames, 'VM')) = []; end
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

function [t, Y] = kb_getm(v, tout)
% Vector logged signal (KBF estimate, 4 components): returns N x 4, one row per sample.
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
if ndims(Y) == 3, Y = reshape(permute(Y, [3 1 2]), size(Y, 3), []); end   % 4 x 1 x N -> N x 4
if size(Y, 1) ~= numel(t) && size(Y, 2) == numel(t), Y = Y.'; end
if size(Y, 1) ~= numel(t) || size(Y, 2) < 4, t = [];  Y = []; end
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
% Next test number: 1 + the highest rNN among the saved files with this tag (step and sine).
n = 1;
f = dir(fullfile(folder, [tag '_*r*.mat']));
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
