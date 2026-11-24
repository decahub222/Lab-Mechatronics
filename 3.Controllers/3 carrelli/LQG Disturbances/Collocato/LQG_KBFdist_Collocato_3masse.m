%% LQG_KBFdist_Collocato_3masse - LQG collocated, 3 masses, Kalman filter WITH DISTURBANCE STATE
% Copy of LQG_Collocato_3masse.m (Momo). Same model, same LQR weights. Only the Kalman filter changes:
% the state is augmented with an unknown force f acting on carriage 1 (input disturbance estimation,
% Mechatronic Systems, Exercise 11, slides 26-28):
%     x_A = [x; f],   f' = 0 + w_F   (random walk)
% f collects everything the linear model does not have on carriage 1: static/Coulomb friction, motor
% dead zone, errors on Ku. Without it, a constant unmodelled force is seen by the filter as a velocity
% (bench test r01, carriage 1 still: v1_hat = 32 mm/s). With it, v1_hat ~ 0 and f_hat is a direct
% estimate of the friction force.
% Optional: active compensation u_comp = K_dist*f_hat, K_dist = -1/Ku (useDistComp = true).
% Simulink: LQG_KBFdist_Collocato_VM_3masse.slx / LQG_KBFdist_Collocato_Real_3masse.slx
% (read K_pp, K_i, A_kbf_d, B_kbf_d, C_kbf_d, D_kbf_d, K_dist, Gp1).
% LQR 3 masse e 3 molle Misura Collocata:
% Uguale al pole placement ma con modifica in modo da scegliere i poli
% ottimi.
clc; clear; close all;

plot_base = false; % Metti a 'true' se vuoi vedere i Bode e il Root Locus del sistema NON controllato

% Definiamo un vettore di frequenze (da 10^-1 a 10^2 Hz) globalmente
f = logspace(-1, 2, 1000); % Frequenze in Hz
w = 2*pi*f;  % Pulsazioni in rad/s
Ts = 0.01;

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

% --- Parametri Meccanici Massa 3 (Nuovi) ---
m3 = 0.566;     % [kg] Massa 3
c3 = 1.03;      % [Ns/m] Smorzamento 3
k3 = 224;       % [N/m] Rigidezza molla 3

% --- Parametri Equivalenti ---
cemf = (Kf * Kv) / R;   % [Ns/m] Smorzamento indotto dalla back-EMF
c1_eq = c1 + cemf;      % [Ns/m] Smorzamento totale SU M1 (meccanico + elettrico)
Kf_R = Kf / R;          % [N/V] Guadagno tensione-forza a bassa frequenza

%% 2) Rappresentazione in state space e Transfer function

% Forza per unità di comando (Duty Cycle da -1 a 1 che diventa tensione Vdc)
Ku = Vdc * Kf_R; % [N] 

% Matrice della Dinamica A (6x6)
% Vettore di stato: x = [v1; v2; v3; p1; p2; p3]
A = [ -c1_eq/m1,          0,          0, -(k1+k2)/m1,       k2/m1,          0;
              0,     -c2/m2,          0,       k2/m2, -(k2+k3)/m2,      k3/m2;
              0,          0,     -c3/m3,           0,       k3/m3,     -k3/m3;
              1,          0,          0,           0,           0,          0;
              0,          1,          0,           0,           0,          0;
              0,          0,          1,           0,           0,          0];

% Matrice di Ingresso B (6x1)
B = [ Ku/m1; 0; 0; 0; 0; 0 ];

% Matrice di Uscita C_pos (3x6)
C_pos = [ 0, 0, 0, 1, 0, 0;   % y1 = pos_1
          0, 0, 0, 0, 1, 0;   % y2 = pos_2
          0, 0, 0, 0, 0, 1 ]; % y3 = pos_3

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
    
    subplot(1,3,1);
    rlocus(Gp1); 
    title('Root Locus - M1 (Collocato)', 'Interpreter', 'latex');
    grid on;
    
    subplot(1,3,2);
    rlocus(Gp2); 
    title('Root Locus - M2', 'Interpreter', 'latex');
    grid on;

    subplot(1,3,3);
    rlocus(Gp3); 
    title('Root Locus - M3', 'Interpreter', 'latex');
    grid on;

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
    semilogx(w, 20*log10(Mag_p3), 'g', 'LineWidth', 1.5); % Aggiunta Massa 3
    ax3.FontSize = 14;
    ax3.TickLabelInterpreter = 'latex';
    ylabel('Magnitudo [dB]', 'Interpreter', 'latex');
    title('Bode Plot: Posizione Masse 1, 2 e 3', 'Interpreter', 'latex');
    legend('Massa 1 ($x_1/V_m$)', 'Massa 2 ($x_2/V_m$)', 'Massa 3 ($x_3/V_m$)', 'Interpreter', 'latex', 'Location', 'SouthWest');

    % Subplot Fase
    ax4 = subplot(2,1,2);
    semilogx(w, Phase_p1, 'b', 'LineWidth', 1.5); hold on; grid on;
    semilogx(w, Phase_p2, 'r', 'LineWidth', 1.5);
    semilogx(w, Phase_p3, 'g', 'LineWidth', 1.5); % Aggiunta Massa 3
    ax4.FontSize = 14;
    ax4.TickLabelInterpreter = 'latex';
    xlabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
    ylabel('Fase [deg]', 'Interpreter', 'latex');
    
end

%% 4) Sintesi del Controllore LQR + Azione Integrale

% 1. Scelta della variabile da controllare e Sistema Aumentato
% Scegliamo di inseguire la posizione della Massa 1 (Collocato)
% Vettore 1x6
C_track = [0, 0, 0, 1, 0, 0]; 

% Sistema Aumentato (7 stati: 6 fisici + 1 integrale)
A_aug = [A, zeros(6,1); 
        -C_track, 0];       
B_aug = [B; 0];


% 2. Definizione dei pesi LQR (Q e R)

% Nuovi Pesi LQR (aggiunti limiti per la massa 3)
% dV1Max  = 0.2;    
% dV2Max  = 5;      
% dV3Max  = 5;      % [m/s] velocità massa 3
% dX1Max  = 0.015;  
% dX2Max  = 0.05;   
% dX3Max  = 0.05;   % [m] posizione massa 3
% dIntMax = 0.001;  
% dUMax   = 0.08; 

% Nuovi Pesi LQR (penalizziamo maggiormente l'errore delle masse lontane)
dV1Max  = 0.2;    
dV2Max  = 1.0;    % (Prima era 5) - stringiamo le tolleranze di velocità
dV3Max  = 1.0;    % (Prima era 5) - stringiamo le tolleranze di velocità
dX1Max  = 0.015;  
dX2Max  = 0.015;  % (Prima era 0.05) - tolleranza 1.5 cm
dX3Max  = 0.015;  % (Prima era 0.05) - tolleranza 1.5 cm
dIntMax = 0.001;  
dUMax   = 0.08;

Q = diag(1 ./ [dV1Max, dV2Max, dV3Max, dX1Max, dX2Max, dX3Max, dIntMax].^2);
R_lqr = 1 / dUMax^2; 

K_aug = lqrd(A_aug, B_aug, Q, R_lqr, Ts);

% Separazione dei guadagni
K_pp = K_aug(1:6); 
K_i = -K_aug(7);

fprintf('\n--- Parametri LQR con Integratore ---\n');
fprintf('K_vel1 = %.4f,  K_vel2 = %.4f,  K_vel3 = %.4f\n', K_pp(1), K_pp(2), K_pp(3));
fprintf('K_pos1 = %.4f,  K_pos2 = %.4f,  K_pos3 = %.4f\n', K_pp(4), K_pp(5), K_pp(6));
fprintf('K_int  = %.4f\n', K_i);


%% --- Discrete Kalman filter with disturbance state (KBF) ---
% Kalman filter tuning knobs
dF          = 0.03;    % [N] std of the random forces on the 3 carriages (as in LQG_Collocato_3masse.m)
sigmaF      = 0.003;   % [N] std of the change of f in one sample (random walk): speed of f_hat.
                       %     Trade-off checked on tests r01, r02 and on the margins (K_dist = 0):
                       %       sigmaF  f_hat time const.  PM/GM no delay   PM/GM 1 delay
                       %       0.001        ~0.3 s         57.4 / 8.8      41.4 / 6.5
                       %       0.003        ~0.1 s         54.1 / 8.8      36.3 / 6.1   <- chosen
                       %       0.010        ~0.03 s        48.8 / 8.9      29.9 / 5.2
                       %     (original 6-state KBF: 60.2 / 8.9 and 44.2 / 6.8)
useDistComp = false;   % true = u_comp = -f_hat/Ku added to the command (active compensation).
                       %     NOT recommended with the current LQR: with sigmaF = 0.003 the margins drop to
                       %     PM 44.3 deg / GM 8.5 dB (no delay) and 25.8 deg / 5.1 dB (1 sample delay).

% 1. Plant + disturbance discretised together (ZOH): x(k+1) = Ad x + Bd u + Ed f
E = [1/m1; 0; 0; 0; 0; 0];                         % f is a force on carriage 1
sys_pe_d = c2d(ss(A, [B, E], C_pos, zeros(3,2)), Ts, 'zoh');
Ad = sys_pe_d.A;  Bd = sys_pe_d.B(:,1);  Ed = sys_pe_d.B(:,2);
% 2. Augmented model, x_A = [x; f]
A_A = [Ad, Ed; zeros(1,6), 1];
B_A = [Bd; 0];
C_A = [C_pos, zeros(3,1)];
fprintf('Observability of the augmented model: rank %d of %d\n', rank(obsv(A_A, C_A)), size(A_A,1));
% 3. Covariances
G = [1/m1 0 0;
     0 1/m2 0;
     0 0 1/m3;
     0 0 0;
     0 0 0;
     0 0 0];
Qk = blkdiag(G * diag([dF^2, dF^2, dF^2]) * G' * Ts^2, sigmaF^2);
Rk = diag([1/221570, 1/221230, 1/221950].^2 / 12);   % encoder quantization
% 4. Steady-state gain (discrete Riccati equation), predictor form as before
[P_obs, poles_obs, Ko_trans] = dare(A_A', C_A', Qk, Rk);
Ko = Ko_trans';
A_kbf_d = A_A - Ko*C_A;                            % 7x7
B_kbf_d = [B_A, Ko];                               % 7x4, inputs [u; x1; x2; x3]
C_kbf_d = eye(7);                                  % outputs [xhat (6); f_hat]
D_kbf_d = zeros(7, 4);
K_dist  = -double(useDistComp)/Ku;                 % gain on f_hat in Sum1 (0 = estimate only)
fprintf('KBF poles |z| = %s\n', mat2str(abs(eig(A_kbf_d)).', 3));
fprintf('Disturbance compensation: %s (K_dist = %.4f)\n', mat2str(useDistComp), K_dist);


%% 7) Margini al banco CON il filtro di Kalman (anello tagliato all'ingresso del motore)
% Il controllore e' quello del modello Simulink: filtro KBF discreto (A_kbf_d, B_kbf_d) che stima
% le velocita', guadagno -K_pp sullo stato stimato e integrale dell'errore (K_i, Eulero in avanti).
% La velocita' NON e' calcolata derivando la posizione: la stima il filtro.
% nd = 0: motore senza ritardo (modello di progetto); nd = 1: un campione di ritardo (caso peggiore,
% verifica di robustezza). Il riferimento non influisce sui margini (K_ff e' fuori dall'anello).
z   = tf('z', Ts);
itr = find(C_track(4:6));            % carrello inseguito: 1 = x1, 2 = x2, 3 = x3
sel = zeros(1, 3);  
sel(itr) = 1;                        % vettore 1x3 che seleziona la posizione corretta per l'integrale
Iz  = Ts/(z - 1);                    % Discrete-Time Integrator (Eulero in avanti, come nel modello)
H = ss(A_kbf_d, B_kbf_d, C_kbf_d, D_kbf_d, Ts);   % filter: [u; x1; x2; x3] -> [xhat; f_hat]
Kh = [K_pp(:).', -K_dist];                          % u = -Kh*[xhat; f_hat] + ... (feedback on the filter outputs)
Hu = H(:, 1);       % 7x1 (effect of u on the filter outputs)
Hy = H(:, 2:4);     % 7x3 (effect of the three positions on the filter outputs)
Gz = c2d(ss(A, B, C_pos, D_pos), Ts, 'zoh');

usaUD = false;                       % true = filtro con lo Unit Delay sul suo ingresso u (come nei modelli fino al 04/11)
if usaUD, d = 1/z; else, d = 1; end

for nd = [0 1]
    Cy = (-Kh*Hy - K_i*Iz*sel) / (1 + Kh*Hu*d);       % full controller: u = Cy*[x1; x2; x3]
    L  = -Cy*Gz / z^nd;                               % guadagno d'anello tagliato in u
    [Gm, Pm, ~, Wcp] = margin(L);
    fprintf('LQG, ritardo %d campioni: stabile = %d, PM = %.1f deg a %.1f Hz, GM = %.1f dB\n', ...
        nd, isstable(feedback(L, 1)), Pm, Wcp/2/pi, 20*log10(Gm));
    figure; margin(L); grid on
    title(sprintf('Loop gain LQG (KBF with disturbance state), delay %d samples', nd));
    figure; nyquist(L); grid on
    title(sprintf('Nyquist LQG (KBF with disturbance state), delay %d samples', nd));
    axis([-3 3 -3 3]); % Forza lo zoom attorno al punto -1
end

