%% LQG_KBFdist_NonCollocato_3masse - LQG NON-collocated (tracks x3), 3 masses, Kalman filter WITH DISTURBANCE STATES
% Copy of LQG_NonCollocato_3masse.m (Momo, version of 19/11 with the new weights, dUMax = 0.09).
% Only the Kalman filter changes: the state is augmented with three unknown forces f1, f2, f3, one on
% each carriage (input disturbance estimation, Mechatronic Systems, Exercise 11, slides 26-28):
%     x_A = [x; f1; f2; f3],   f' = 0 + w_F   (random walk)
% In the non-collocated case the friction of carriages 2 and 3 matters (they are moved only through
% the springs), so one disturbance per carriage is used. Offline check on tests r01, r02 (filter
% replayed on the logged data, carriages still): velocity bias of the 6-state filter 30 / 7.6 / 7.4
% mm/s, with the three disturbance states ~0 on all three; f_hat = -1.22 / -0.14 / -0.22 N (r01).
% Optional: active compensation of f1 only (the only actuated carriage), K_dist = [-1/Ku 0 0].
% Simulink: LQG_KBFdist_NonCollocato_VM_3masse.slx / LQG_KBFdist_NonCollocato_Real_3masse.slx
% (read K_pp, K_i, A_kbf_d, B_kbf_d, C_kbf_d, D_kbf_d, K_dist, Gp3).
% LQR 3 masse e 3 molle Misura NON Collocata:
% Uguale al pole placement ma con modifica in modo da scegliere i poli
% ottimi.
clc; clear; close all;

plot_base = false; % Metti a 'true' se vuoi vedere i Bode e il Root Locus del sistema NON controllato

% Definiamo un vettore di frequenze (da 10^-1 a 10^2 Hz) globalmente
f = logspace(-1, 2, 1000); % Frequenze in Hz
w = 2*pi*f;                % Pulsazioni in rad/s
Ts = 0.01;                 % [s] tempo di campionamento (serve gia' a lqrd, sezione 4)

%%  1) Data
% --- Parametri Elettrici e del Motore --- 
% Rimangono invariati rispetto a prima
R = 0.698;      % [Ohm] Resistenza di armatura
Kf = 1.533;     % [N/A] Costante di forza
Kv = 1.477;     % [Vs/m] Costante di back-EMF
Vdc = 24;       % [V] Tensione di alimentazione

% --- Parametri Meccanici Massa 1 ---
m1 = 0.709;     % [kg] Massa del carrello 1
c1 = 1.697;     % [Ns/m] Smorzamento viscoso meccanico carrello 1
k1 = 306.4;     % [N/m] Rigidezza molla 1 (es. tra telaio e massa 1)

% --- Parametri Meccanici Massa 2 ---
% (Carica i tuoi file .mat in MATLAB e inserisci qui i valori estratti)
m2 = 0.5445;       % [kg] Massa del carrello 2
c2 = 0.9604;       % [Ns/m] Smorzamento viscoso meccanico carrello 2
k2 = 683.49;       % [N/m] Rigidezza molla 2 (es. tra massa 1 e massa 2)

% --- Parametri Meccanici Massa 3 ---
m3 = 0.566;       % [kg] Massa del carrello 3
c3 = 1.03;        % [Ns/m] Smorzamento viscoso meccanico carrello 3
k3 = 224;         % [N/m] Rigidezza molla 3 (dinamica)

% --- Parametri Equivalenti ---
cemf = (Kf * Kv) / R;   % [Ns/m] Smorzamento indotto dalla back-EMF
c1_eq = c1 + cemf;      % [Ns/m] Smorzamento totale SU M1 (meccanico + elettrico)
Kf_R = Kf / R;          % [N/V] Guadagno tensione-forza a bassa frequenza

%% 2) Rappresentazione in state space e Transfer function

% Forza per unità di comando (Duty Cycle da -1 a 1 che diventa tensione Vdc)
Ku = Vdc * Kf_R; % [N] 

% Matrice della Dinamica A (6x6)
% Vettore di stato: x = [vel_1; vel_2; vel_3; pos_1; pos_2; pos_3]
A = [ -c1_eq/m1,          0,          0, -(k1+k2)/m1,       k2/m1,           0;
              0,     -c2/m2,          0,       k2/m2, -(k2+k3)/m2,       k3/m2;
              0,          0,     -c3/m3,           0,       k3/m3,      -k3/m3;
              1,          0,          0,           0,           0,           0;
              0,          1,          0,           0,           0,           0;
              0,          0,          1,           0,           0,           0];

% Matrice di Ingresso B (6x1)
B = [ Ku/m1; 0; 0; 0; 0; 0 ];

% Matrice di Uscita C_pos (3x6) - Misuriamo le 3 posizioni
C_pos = [ 0, 0, 0, 1, 0, 0;
          0, 0, 0, 0, 1, 0;
          0, 0, 0, 0, 0, 1 ];

D_pos = zeros(3,1);

% Calcolo dei poli a ciclo aperto (autovalori della matrice A)
% Ci aspetteremo 4 poli complessi coniugati (2 risonanze)
omega = eig(A);
fprintf('\nPoli del sistema ad anello aperto (naturale):\n');
disp(omega);

% Estrazione della Funzione di Trasferimento
[Num, Den] = ss2tf(A, B, C_pos, D_pos, 1);
Gp1 = tf(Num(1,:), Den);
Gp2 = tf(Num(2,:), Den);
Gp3 = tf(Num(3,:), Den);

%% 3) Grafici (senza controllore)
if plot_base
    % 1. Root Locus (con controllore proporzionale Kp):
    % Dividiamo la figure in tre per confrontare il luogo delle radici
    FigTag1 = figure;
    subplot(1,3,1); rlocus(Gp1); title('Root Locus - M1', 'Interpreter', 'latex'); grid on;
    subplot(1,3,2); rlocus(Gp2); title('Root Locus - M2', 'Interpreter', 'latex'); grid on;
    subplot(1,3,3); rlocus(Gp3); title('Root Locus - M3 (Non Collocato)', 'Interpreter', 'latex'); grid on;

    % 2. Bode Plot Comparativo delle Posizioni (Gp1, Gp2, Gp3)
    FigTag3 = figure;

    % Estrazione dati di Bode per le tre masse
    [Mag_p1, Phase_p1] = bode(Gp1, w);
    Mag_p1 = squeeze(Mag_p1); Phase_p1 = squeeze(Phase_p1);

    [Mag_p2, Phase_p2] = bode(Gp2, w);
    Mag_p2 = squeeze(Mag_p2); Phase_p2 = squeeze(Phase_p2);

    [Mag_p3, Phase_p3] = bode(Gp3, w);
    Mag_p3 = squeeze(Mag_p3); Phase_p3 = squeeze(Phase_p3);

    % Subplot Magnitudo
    ax3 = subplot(2,1,1);
    semilogx(w, 20*log10(Mag_p1), 'b', 'LineWidth', 1.5); hold on; grid on;
    semilogx(w, 20*log10(Mag_p2), 'r', 'LineWidth', 1.5);
    semilogx(w, 20*log10(Mag_p3), 'g', 'LineWidth', 1.5);
    ax3.FontSize = 14;
    ax3.TickLabelInterpreter = 'latex';
    ylabel('Magnitudo [dB]', 'Interpreter', 'latex');
    title('Bode Plot: Posizione Masse 1, 2 e 3', 'Interpreter', 'latex');
    legend('Massa 1 ($x_1/V_m$)', 'Massa 2 ($x_2/V_m$)', 'Massa 3 ($x_3/V_m$)', 'Interpreter', 'latex', 'Location', 'SouthWest');

    % Subplot Fase
    ax4 = subplot(2,1,2);
    semilogx(w, Phase_p1, 'b', 'LineWidth', 1.5); hold on; grid on;
    semilogx(w, Phase_p2, 'r', 'LineWidth', 1.5);
    semilogx(w, Phase_p3, 'g', 'LineWidth', 1.5);
    ax4.FontSize = 14;
    ax4.TickLabelInterpreter = 'latex';
    xlabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
    ylabel('Fase [deg]', 'Interpreter', 'latex');
end

%% 4) Sintesi del Controllore LQR + Azione Integrale

% 1. Scelta della variabile da controllare e Sistema Aumentato
% Inseguiamo la posizione della Massa 3 (Non Collocato estremo)
C_track = [0, 0, 0, 0, 0, 1]; 

% Sistema aumentato (7 stati: 6 del plant + 1 integrale)
A_aug = [A, zeros(6,1); 
    -C_track, 0];       
B_aug = [B; 0];

% Definizione pesi LQR (ora ci sono 3 velocità e 3 posizioni)
% dV1Max  = 0.5; dV2Max = 5; dV3Max = 5;
% dX1Max  = 0.05; dX2Max = 0.02; dX3Max = 0.02; 
% dIntMax = 5e-3;% prima era 2e-3 
% dUMax = 0.1;

dV1Max  = 0.5;  dV2Max = 5;  dV3Max = 5;
dX1Max  = 0.05; dX2Max = 0.05;   % era 0.02: x2 può scostarsi, deve tendere S3 per vincere l'attrito
dX3Max  = 0.01;                  % era 0.02: più peso sull'errore del carrello inseguito
dIntMax = 3.5e-3;                % era 5e-3: azione integrale più rapida
dUMax   = 0.09;                  % era 0.1: comando un po' più dolce, recupera margine

Q = diag(1 ./ [dV1Max, dV2Max, dV3Max, dX1Max, dX2Max, dX3Max, dIntMax].^2);
R_lqr = 1 / dUMax^2;

K_aug = lqrd(A_aug, B_aug, Q, R_lqr, Ts);
K_pp = K_aug(1:6); 
K_i = -K_aug(7);

fprintf('\n--- Parametri LQR con Integratore ---\n');
fprintf('K_vel1 = %.4f, K_vel2 = %.4f, K_vel3 = %.4f\n', K_pp(1), K_pp(2), K_pp(3));
fprintf('K_pos1 = %.4f, K_pos2 = %.4f, K_pos3 = %.4f\n', K_pp(4), K_pp(5), K_pp(6));
fprintf('K_int  = %.4f\n', K_i);

%% --- Discrete Kalman filter with disturbance states (KBF) ---
% Kalman filter tuning knobs
dF          = 0.01;     % [N] std of the random forces on the 3 carriages (as in LQG_NonCollocato_3masse.m)
sigmaF      = 0.0005;   % [N] std of the change of each f in one sample (random walk): speed of f_hat.
                        %     Trade-off with the margins (these LQR weights, K_dist = 0):
                        %       sigmaF  f_hat time const.  PM/GM no delay   PM/GM 1 delay
                        %       0.0005       ~0.2 s         48.1 / 10.2     30.8 / 6.3   <- chosen
                        %       0.001        ~0.1 s         45.9 /  9.7     28.3 / 6.1
                        %       0.003        ~0.03 s        42.8 /  9.2     24.6 / 5.7
                        %     (original 6-state KBF: 51.3 / 10.1 and 34.1 / 6.8)
useDistComp = false;    % true = u_comp = -f1_hat/Ku (compensation of the force on carriage 1 only)

% 1. Plant + disturbances discretised together (ZOH): x(k+1) = Ad x + Bd u + Ed f
nDist = 3;
E = [diag([1/m1, 1/m2, 1/m3]); zeros(3)];             % f_i is a force on carriage i
sys_pe_d = c2d(ss(A, [B, E], C_pos, zeros(3, 1+nDist)), Ts, 'zoh');
Ad = sys_pe_d.A;  Bd = sys_pe_d.B(:,1);  Ed = sys_pe_d.B(:,2:end);
% 2. Augmented model, x_A = [x; f1; f2; f3]
A_A = [Ad, Ed; zeros(nDist,6), eye(nDist)];
B_A = [Bd; zeros(nDist,1)];
C_A = [C_pos, zeros(3,nDist)];
fprintf('Observability of the augmented model: rank %d of %d\n', rank(obsv(A_A, C_A)), size(A_A,1));
% 3. Covariances
G  = [1/m1, 0, 0;
      0, 1/m2, 0;
      0, 0, 1/m3;
      0, 0, 0;
      0, 0, 0;
      0, 0, 0];
Qk = blkdiag(G * diag([dF^2, dF^2, dF^2]) * G' * Ts^2, sigmaF^2*eye(nDist));
Rk = diag([1/221570, 1/221230, 1/221950].^2/12);       % encoder quantization
% 4. Steady-state gain (discrete Riccati equation), predictor form as before
[P_obs, poles_obs, Ko_trans] = dare(A_A', C_A', Qk, Rk);
Ko = Ko_trans';
A_kbf_d = A_A - Ko*C_A;                                % 9x9
B_kbf_d = [B_A, Ko];                                   % 9x4, inputs [u; x1; x2; x3]
C_kbf_d = eye(6+nDist);                                % outputs [xhat (6); f1_hat; f2_hat; f3_hat]
D_kbf_d = zeros(6+nDist, 4);
K_dist  = [-double(useDistComp)/Ku, 0, 0];             % row gain on f_hat in Sum1 (zeros = estimate only)
fprintf('KBF poles |z| = %s\n', mat2str(abs(eig(A_kbf_d)).', 3));
fprintf('Disturbance compensation: %s\n', mat2str(useDistComp));


%% 7) Margini al banco CON il filtro di Kalman (anello tagliato all'ingresso del motore)
% Il controllore e' quello del modello Simulink: filtro KBF discreto (A_kbf_d, B_kbf_d) che stima
% le velocita', guadagno -K_pp sullo stato stimato e integrale dell'errore (K_i, Eulero in avanti).
% La velocita' NON e' calcolata derivando la posizione: la stima il filtro.
% nd = 0: motore senza ritardo (modello di progetto); nd = 1: un campione di ritardo (caso peggiore,
% verifica di robustezza). Il riferimento non influisce sui margini (K_ff e' fuori dall'anello).
z   = tf('z', Ts);
itr = find(C_track(4:6)); % Le posizioni ora sono indici 4, 5 e 6 di C_track
sel = zeros(1, 3);  sel(itr) = 1; % Sceglie la massa target per l'integratore
Iz  = Ts/(z - 1);                    % Discrete-Time Integrator (Eulero in avanti, come nel modello)
% Filtro a 6 stati, 4 ingressi (1 input u + 3 output sensori y)
H   = ss(A_kbf_d, B_kbf_d, C_kbf_d, D_kbf_d, Ts);   % filter: [u; x1; x2; x3] -> [xhat; f_hat]
Kh  = [K_pp(:).', -K_dist];                          % u = -Kh*[xhat; f_hat] + ... (feedback on the filter outputs)
Hu  = H(:, 1);
Hy  = H(:, 2:4);
% Impianto a 3 uscite e 6 stati
Gz  = c2d(ss(A, B, C_pos, 0), Ts, 'zoh');

usaUD = false;                       % true = filtro con lo Unit Delay sul suo ingresso u (come nei modelli fino al 04/11)
if usaUD, d = 1/z; else, d = 1; end

for nd = [0 1]
    Cy = (-Kh*Hy - K_i*Iz*sel) / (1 + Kh*Hu*d);       % full controller: u = Cy*[x1; x2; x3]
    L  = -Cy*Gz / z^nd;                               % guadagno d'anello tagliato in u
    [Gm, Pm, ~, Wcp] = margin(L);
    fprintf('LQG, ritardo %d campioni: stabile = %d, PM = %.1f deg a %.1f Hz, GM = %.1f dB\n', ...
        nd, isstable(feedback(L, 1)), Pm, Wcp/2/pi, 20*log10(Gm));
    figure; margin(L); grid on
    title(sprintf('Loop gain LQG (KBF with disturbance states), delay %d samples', nd));
    figure; nyquist(L); grid on
    title(sprintf('Nyquist LQG (KBF with disturbance states), delay %d samples', nd));
    xlim([-3, 1]);
    ylim([-2, 2]);
end
