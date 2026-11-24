function T = lm_load_test(c)
%LM_LOAD_TEST Loads the lab test of controller c (an element of lm_controllers) in a common format.
%   T.name           file name of the test (without .mat)
%   T.bench / T.vm   structs with t_u, u, tx{j}, x{j} (positions [m]); T.vm is empty when the
%                    virtual-model u is not saved in the file (it is then simulated by plot_comando_u.m)
%   T.ref            [m] step reference (NaN for the trajectory tests)
%   T.refSig         struct t, r: reference of the tracked carriage, for the plots
%   T.tracked        tracked carriage
%   T.usat           saturation of u
%   T.G              gains of the controller used in the test (see lm_closed_loop.m)
%   T.designWS       workspace of the design script (only when the gains come from it)

P = lm_paths();
f = fullfile(P.controllers, c.data);
if ~isfile(f), error('lm_load_test: file not found: %s', f); end
[~, T.name] = fileparts(f);
s = load(f);
n = c.nCarts;
T.bench = [];  T.vm = [];  T.note = '';  T.designWS = [];
T.usat = 0.5;  T.tracked = 1;  T.ref = NaN;
if strcmp(c.conf, 'nc'), T.tracked = n; end
G = struct('arch', c.arch, 'n', n);

switch c.fmt
    case 'salva'                                   % salva_prova_LQR / _LQG / _KBFdist scripts
        Pv = s.prova;
        T.bench = from_dati(s.dati, n);
        if isfield(s, 'dati_vm') && ~isempty(s.dati_vm.u), T.vm = from_dati(s.dati_vm, n); end
        T.ref  = Pv.reference_m;
        T.usat = Pv.u_sat;
        if isfield(Pv, 'tracked_carriage'), T.tracked = Pv.tracked_carriage; end
        if isfield(Pv, 'note'), T.note = char(Pv.note); end
        if isfield(Pv, 'K_aug_num'), K = Pv.K_aug_num; else, K = str2num(Pv.K_aug); end %#ok<ST2NM>
        K = K(:).';
        switch c.arch
            case 'sf'                              % LQR without Kalman filter
                G.Kv = K(1:n);  G.Kp = K(n+1:2*n);  G.Ki = -K(end);
                G.Kff = static_ff(n, T.tracked);   % block K_ff = 1/dcgain(Gp<tracked>)
            case 'lqg'
                kb = Pv.kbf;
                G.Ad = kb.Ad;  G.Bd = kb.Bd;
                G.Akf = kb.A_kbf_d;  G.Bkf = kb.B_kbf_d;
                if isfield(kb, 'C_kbf_d'), G.Ckf = kb.C_kbf_d; else, G.Ckf = eye(size(G.Akf, 1)); end
                G.Kpp = K(1:2*n);  G.Ki = -K(end);
                G.Kff = Pv.K_ff;
                if isnan(G.Kff), G.Kff = static_ff(n, T.tracked); end
                G.Kd = [];
                if isfield(kb, 'K_dist'), G.Kd = kb.K_dist(:).'; end
                G.kbfDelay = isfield(Pv, 'kbf_input_delay') && Pv.kbf_input_delay;
        end

    case 'traj'                                    % LQG + trajectory tests
        T.bench = from_traj(s.bench, n);
        T.vm    = from_traj(s.vm, n);
        T.tracked = s.design.traj.tracked;
        if isfield(s, 'info') && isfield(s.info, 'note'), T.note = char(s.info.note); end
        tj = s.design.traj;
        T.refSig = struct('t', tj.t, 'r', tj.(sprintf('x%d', T.tracked)));
        [A, B] = lm_plant(n);
        sysd = c2d(ss(A, B, eye(2*n), 0), 0.01, 'zoh');
        G.Ad = sysd.A;  G.Bd = sysd.B;
        G.Akf = s.design.A_kbf_d;  G.Bkf = s.design.B_kbf_d;  G.Ckf = eye(size(G.Akf, 1));
        G.Kpp = s.design.K_pp(:).';  G.Ki = s.design.K_i;
        G.Kff = static_ff(n, T.tracked);           % only for the feedback-loop transfer function
        G.Kd = [];  G.kbfDelay = false;
        G.feedforward = 'trajectory';

    case 'pp'                                      % pole placement salva_prova.m
        Pv = s.prova;
        T.bench = from_dati(s.dati, n);
        T.ref  = Pv.reference_m;
        T.usat = Pv.u_sat;
        if isfield(Pv, 'note'), T.note = char(Pv.note); end
        T.stepTime = 0;
        if isfield(Pv, 'step_time_s') && ~isempty(Pv.step_time_s), T.stepTime = Pv.step_time_s; end
        K = Pv.K_aug;  if ischar(K) || isstring(K), K = str2num(K); end %#ok<ST2NM>
        K = K(:).';
        G.Kv = K(1:n);  G.Kp = K(n+1:2*n);  G.Ki = -K(end);
        G.Kff = 0;                                 % the bench models have no K_ff block

    case 'pid'                                     % PID: simout (x1) + u_C1_S1_rN.mat (u)
        [tx, x] = ts2v(s.simout);
        fu = fullfile(fileparts(f), strrep([T.name '.mat'], 'PID_', 'u_'));
        if ~isfile(fu), error('lm_load_test: u not saved for %s (missing %s).', T.name, fu); end
        su = load(fu);
        [tu, u] = ts2v(su.u_log);
        T.bench = struct('t_u', tu, 'u', u, 'tx', {{tx}}, 'x', {{x}});
        % Gains and reference read from the bench model
        mdlFile = fullfile(P.controllers, c.design);
        [~, mdl] = fileparts(mdlFile);
        wasLoaded = bdIsLoaded(mdl);
        if ~wasLoaded, load_system(mdlFile); end
        b = [mdl '/Discrete PID Controller'];
        G.P = str2double(get_param(b, 'P'));  G.I = str2double(get_param(b, 'I'));
        G.D = str2double(get_param(b, 'D'));  G.N = str2double(get_param(b, 'N'));
        G.IFormula = get_param(b, 'IntegratorMethod');  G.DFormula = get_param(b, 'FilterMethod');
        T.usat = str2double(get_param(b, 'UpperSaturationLimit'));
        T.stepTime = str2double(get_param([mdl '/Step'], 'Time'));
        if ~wasLoaded, close_system(mdl, 0); end
        % The Step amplitude was changed between the tests (10 or 20 mm) and is not saved in the
        % files: the reference is taken as the final position rounded to 1 mm.
        T.ref = round(mean(x(tx >= tx(end) - 0.5))*1e3)/1e3;

    case 'raw'                                     % u_log, x1_log, x2_log saved by hand
        [tu, u] = ts2v(s.u_log);
        tx = cell(1, n);  x = cell(1, n);
        for j = 1:n, [tx{j}, x{j}] = ts2v(s.(sprintf('x%d_log', j))); end
        T.bench = struct('t_u', tu, 'u', u, 'tx', {tx}, 'x', {x});
        ws = lm_run_design(fullfile(P.controllers, c.design));   % gains not saved: design script
        T.designWS = ws;
        G.Kv = ws.K_pp(1:n);  G.Kp = ws.K_pp(n+1:2*n);  G.Ki = ws.K_i;  G.Kff = ws.K_ff;
        T.ref = 0.01;                              % Constant block of LQR_NonCollocato_Real.slx
        T.tracked = find(ws.C_track(n+1:2*n));
end

if ~isfield(T, 'refSig') || isempty(T.refSig)
    t0 = 0;  if isfield(T, 'stepTime'), t0 = T.stepTime; end
    tEnd = T.bench.t_u(end);
    T.refSig = struct('t', [0; t0; t0; tEnd], 'r', [0; 0; T.ref; T.ref]);
end
if ~isfield(T, 'stepTime'), T.stepTime = 0; end
T.G = G;
end

%% ------------------------------------------------------------------------------------------------
function d = from_dati(D, n)
tx = cell(1, n);  x = cell(1, n);
for j = 1:n
    if isfield(D, sprintf('x%d', j))
        tx{j} = D.(sprintf('t_x%d', j))(:);  x{j} = D.(sprintf('x%d', j))(:);
    end
end
d = struct('t_u', D.t_u(:), 'u', D.u(:), 'tx', {tx}, 'x', {x});
end

function d = from_traj(D, n)
d = [];
if ~isstruct(D), return; end
tx = cell(1, n);  x = cell(1, n);
for j = 1:n
    tx{j} = D.(sprintf('t%d', j))(:);  x{j} = D.(sprintf('x%d', j))(:);
end
d = struct('t_u', D.tu(:), 'u', D.u(:), 'tx', {tx}, 'x', {x});
end

function [t, y] = ts2v(v)
if isa(v, 'timeseries')
    t = v.Time;  y = squeeze(v.Data);
elseif isstruct(v) && isfield(v, 'time')
    t = v.time;  y = v.signals(1).values;
else
    error('lm_load_test: unsupported logged signal format (%s).', class(v));
end
t = double(t(:));  y = double(y(:));
end

function Kff = static_ff(n, itr)
% 1/dcgain(Gp_tracked): same as the K_ff blocks of the bench models
[A, B, Cp] = lm_plant(n);
Kff = 1/(Cp(itr, :)*(-A\B));
end
