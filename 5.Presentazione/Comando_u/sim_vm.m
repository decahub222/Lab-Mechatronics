function V = sim_vm(c, T, P)
%SIM_VM Simulates the Simulink virtual model of controller c with the gains, reference and duration
% of lab test T (from lm_load_test). Used by plot_comando_u.m for the controllers whose .mat file does
% not contain the virtual-model u. Returns V with fields t_u, u, tx{j}, x{j}.
% c.vm is either a path relative to 3.Controllers (a *_VM.slx of the repository) or the name of a
% model built by crea_VM.m in the temporary folder P.vm (outside the repository).
% Simulink cache files (.slxc, slprj) are written in P.vm too, never in the repository.
if ~isfolder(P.vm), mkdir(P.vm); end
cfg  = Simulink.fileGenControl('getConfig');
oldC = {cfg.CacheFolder, cfg.CodeGenFolder};
Simulink.fileGenControl('set', 'CacheFolder', P.vm, 'CodeGenFolder', P.vm);
restoreGen = onCleanup(@() Simulink.fileGenControl('set', 'CacheFolder', oldC{1}, 'CodeGenFolder', oldC{2}));
if contains(c.vm, filesep) || endsWith(c.vm, '.slx')
    mdlFile = fullfile(P.controllers, c.vm);
else
    mdlFile = fullfile(P.vm, [c.vm '.slx']);
end
[~, mdl] = fileparts(mdlFile);
if ~isfile(mdlFile)                             % virtual models built from the repository bench models
    switch mdl
        case 'LQR_NonCollocato_VM'
            crea_VM(fullfile('2 carrelli', 'LQR', 'Non Collocato', 'LQR_NonCollocato_Real.slx'), mdl);
        case 'PolePlacement_2masse_VMrepo'
            crea_VM(fullfile('2 carrelli', 'Pole Placement', 'PolePlacement_2masse.slx'), mdl);
        otherwise
            error('virtual model not found: %s', mdlFile);
    end
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(mdlFile);
cleanup = onCleanup(@() close_system(mdl, 0));
G = T.G;
in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('StopTime', num2str(T.bench.t_u(end), '%.4f'));
uName = 'u_log';  xNames = arrayfun(@(j) sprintf('x%d_log', j), 1:c.nCarts, 'UniformOutput', false);
switch mdl
    case 'PolePlacement_2masse_VMrepo'
        % Built by crea_VM.m from 3.Controllers/2 carrelli/Pole Placement/PolePlacement_2masse.slx
        % (same controller as the lab tests: no K_ff, reference into the integrator). The reference
        % of that model is a Sine Wave: here it becomes a constant (amplitude 0, bias = reference).
        in = in.setVariable('K_pp', [G.Kv, G.Kp]).setVariable('K_i', G.Ki).setVariable('Ts', 0.01);
        in = in.setBlockParameter([mdl '/Sine Wave'], 'Amplitude', '0', ...
                                  [mdl '/Sine Wave'], 'Bias', num2str(T.ref, '%.6g'));
    otherwise                                   % models that read the design-script workspace
        f = fieldnames(T.designWS);
        for k = 1:numel(f)
            v = T.designWS.(f{k});
            if isnumeric(v) || islogical(v) || isa(v, 'lti'), in = in.setVariable(f{k}, v); end
        end
end
out = sim(in);
tout = [];  try, tout = out.tout; catch, end
[tu, u] = getsig(out.get(uName), tout);
tx = cell(1, c.nCarts);  x = cell(1, c.nCarts);
for j = 1:numel(xNames)
    if any(strcmp(out.who, xNames{j})), [tx{j}, x{j}] = getsig(out.get(xNames{j}), tout); end
end
V = struct('t_u', tu, 'u', u, 'tx', {tx}, 'x', {x});
end

function [t, y] = getsig(v, tout)
if isa(v, 'timeseries'),                       t = v.Time;  y = squeeze(v.Data);
elseif isstruct(v) && isfield(v, 'time'),      t = v.time;  y = v.signals(1).values;
else,                                          t = tout;    y = v;
end
t = double(t(:));  y = double(y(:));
if numel(t) ~= numel(y)          % Array format logged at Ts = 0.01 s with a finer solver step
    t = (0:numel(y)-1).'*0.01;
end
end
