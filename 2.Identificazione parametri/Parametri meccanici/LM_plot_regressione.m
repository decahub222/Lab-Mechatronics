%% Regressione delle ampiezze picco-picco del decadimento libero
% Eseguire questo file da MATLAB. Lasciare vuoto per la selezione automatica.
clear; clc; close all;

nomeProva = 'C2_S2_w0_r1.mat';  % Esempio: 'C1_S1_w0_r1.mat'

cartella = fileparts(mfilename('fullpath'));
cartellaDati = fullfile(cartella, 'data_identification');
parametri = load(fullfile(cartella, 'LM_mech_params.mat'), 'LM_ID');
cpm = parametri.LM_ID.cpm;  % Calibrazione encoder salvata [counts/m]
opts = struct('hystFrac', 0.03, 'minFrac', 0.05, ...
              'minHalf', 2, 'minAmp_mm', 5);

if isempty(nomeProva)
    prove = dir(fullfile(cartellaDati, 'C*_S*_w*_r*.mat'));
else
    prove = dir(fullfile(cartellaDati, nomeProva));
end

risultato = [];
fileSelezionato = '';
for n = 1:numel(prove)
    nome = prove(n).name;
    id = regexp(nome, '^C([1-3])_\w+_w\d+_r\d+\.mat$', 'tokens', 'once');
    if isempty(id), continue; end
    carrello = str2double(id{1});
    [t, counts] = loadTest(fullfile(cartellaDati, nome), carrello);
    prova = analyseFreeDecay(t, counts / cpm(carrello), opts);
    if ~prova.valid, continue; end

    fitCompleto = prova.nHalf >= 4 && prova.r > 0 && ...
                  prova.r < 1 && prova.Delta > 0;
    if isempty(risultato) || fitCompleto
        risultato = prova;
        fileSelezionato = nome;
    end
    if fitCompleto, break; end
end
assert(~isempty(risultato), 'Nessuna prova valida corrispondente alla selezione.');

p = 1e3 * abs(diff(risultato.xExt));  % [mm]
p_h = p(1:end-1);
p_h1 = p(2:end);
rFit = risultato.r;
Delta_mm = 1e3 * risultato.Delta;
deltaLog = max(0, -2*log(rFit));
pRetta = [0, max(p_h)];

figure('Name', 'Regressione del decadimento libero', 'Color', 'w', ...
       'Units', 'pixels', 'Position', [100 100 800 600]);
hDati = scatter(p_h, p_h1, 48, 'filled');
hold on;
hRetta = plot(pRetta, rFit*pRetta - Delta_mm, 'LineWidth', 1.8);
hIntercetta = plot(0, -Delta_mm, 's', 'MarkerSize', 8, ...
                   'MarkerEdgeColor', 'k', 'MarkerFaceColor', [1 0.72 0.25]);
xlim([-0.05, 1.05] * max(p_h));
xline(0, ':', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
grid on;
box on;
pbaspect([4 3 1]);
set(gca, 'FontSize', 13);
xlabel('Ampiezza precedente p_h [mm]');
ylabel('Ampiezza successiva p_{h+1} [mm]');
title(fileSelezionato, 'Interpreter', 'none');
etichetta = sprintf('Retta stimata: r = %.4f, \\Delta = %.3f mm, \\delta = %.4f', ...
                    rFit, Delta_mm, deltaLog);
etichettaIntercetta = sprintf('Intercetta: -\\Delta = %.3f mm', -Delta_mm);
legend([hDati, hRetta, hIntercetta], ...
       {'Coppie sperimentali', etichetta, etichettaIntercetta}, ...
       'Location', 'northwest', 'Interpreter', 'tex', 'FontSize', 12);
hold off;

%% Funzioni riprese dallo script di identificazione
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


