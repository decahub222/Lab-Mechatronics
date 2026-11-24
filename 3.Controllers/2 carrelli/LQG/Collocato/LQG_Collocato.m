% LQR 2 masse e 2 molle Misura Collocata:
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

% --- Parametri Equivalenti ---
cemf = (Kf * Kv) / R;   % [Ns/m] Smorzamento indotto dalla back-EMF
c1_eq = c1 + cemf;      % [Ns/m] Smorzamento totale SU M1 (meccanico + elettrico)
Kf_R = Kf / R;          % [N/V] Guadagno tensione-forza a bassa frequenza

%% 2) Rappresentazione in state space e Transfer function

% Forza per unità di comando (Duty Cycle da -1 a 1 che diventa tensione Vdc)
Ku = Vdc * Kf_R; % [N] 

% Matrice della Dinamica A (4x4)
% Vettore di stato: x = [vel_1; vel_2; pos_1; pos_2]
A = [ -c1_eq/m1,          0, -(k1 + k2)/m1,     k2/m1;  % eq accelerazione massa 1
    0,    -c2/m2,          k2/m2,    -k2/m2;  % eq accelerazione massa 2
    1,          0,             0,         0;  % eq cinematica d(pos1)/dt = vel1
    0,          1,             0,         0]; % eq cinematica d(pos2)/dt = vel2

% Matrice di Ingresso B (4x1)
B = [ Ku/m1;   % il motore agisce sulla massa 1
    0;   % il motore NON agisce sulla massa 2
    0; 
    0];

% Matrice di Uscita C_pos (2x4)
% Estraiamo le due posizioni (terzo e quarto stato) per calcolare le Transfer Functions
C_pos = [0, 0, 1, 0;   % y1 = pos_1
    0, 0, 0, 1];  % y2 = pos_2

D_pos = zeros(2,1);

% Calcolo dei poli a ciclo aperto (autovalori della matrice A)
% Ci aspetteremo 4 poli complessi coniugati (2 risonanze)
omega = eig(A);
fprintf('\nPoli del sistema ad anello aperto (naturale):\n');
disp(omega);

% Estrazione della Funzione di Trasferimento
[Num, Den] = ss2tf(A, B, C_pos, D_pos, 1);

Gp1 = tf(Num(1,:), Den); % Transfer Funct. Posizione Massa 1 (x1 / Vm)
Gp2 = tf(Num(2,:), Den); % Transfer Funct. Posizione Massa 2 (x2 / Vm)

%% 3) Grafici (senza controllore)
if plot_base
    % 1. Root Locus (con controllore proporzionale Kp):
    % Dividiamo la figure in due per confrontare il luogo delle radici
    FigTag1 = figure;
    
    subplot(1,2,1);
    rlocus(Gp1); 
    title('Root Locus - Massa 1 (Collocato)', 'Interpreter', 'latex');
    grid on;
    
    subplot(1,2,2);
    rlocus(Gp2); 
    title('Root Locus - Massa 2 (Non Collocato)', 'Interpreter', 'latex');
    grid on;

    % 2. Bode Plot Comparativo delle Posizioni (Gp1 vs Gp2)
    FigTag3 = figure;
    
    % Estrazione dati di Bode per entrambe le masse
    [Mag_p1, Phase_p1] = bode(Gp1, w);
    Mag_p1 = squeeze(Mag_p1); Phase_p1 = squeeze(Phase_p1);
    
    [Mag_p2, Phase_p2] = bode(Gp2, w);
    Mag_p2 = squeeze(Mag_p2); Phase_p2 = squeeze(Phase_p2);

    % Subplot Magnitudo
    ax3 = subplot(2,1,1);
    semilogx(w, 20*log10(Mag_p1), 'b', 'LineWidth', 1.5); hold on; grid on;
    semilogx(w, 20*log10(Mag_p2), 'r', 'LineWidth', 1.5);
    ax3.FontSize = 14;
    ax3.TickLabelInterpreter = 'latex';
    ylabel('Magnitudo [dB]', 'Interpreter', 'latex');
    title('Bode Plot: Posizione Massa 1 vs Massa 2', 'Interpreter', 'latex');
    legend('Massa 1 ($x_1/V_m$)', 'Massa 2 ($x_2/V_m$)', 'Interpreter', 'latex', 'Location', 'SouthWest');

    % Subplot Fase
    ax4 = subplot(2,1,2);
    semilogx(w, Phase_p1, 'b', 'LineWidth', 1.5); hold on; grid on;
    semilogx(w, Phase_p2, 'r', 'LineWidth', 1.5);
    ax4.FontSize = 14;
    ax4.TickLabelInterpreter = 'latex';
    xlabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
    ylabel('Fase [deg]', 'Interpreter', 'latex');
    
end

%% 4) Sintesi del Controllore LQR + Azione Integrale

% 1. Scelta della variabile da controllare e Sistema Aumentato
% Scegliamo di inseguire la posizione della Massa 1 (Collocato) per iniziare.
% Per inseguire la Massa 2, cambia questo vettore in [0, 0, 0, 1]
C_track = [0, 0, 1, 0]; 

% Le nuove matrici includono un QUINTO stato fittizio (l'integrale dell'errore)
% la cui derivata è pari all'errore (riferimento - posizione tracciata)
A_aug = [A, zeros(4,1); 
    -C_track, 0];       
B_aug = [B; 0];

% 2. Definizione dei pesi LQR (Q e R)
% Q = diag([peso_vel1, peso_vel2, peso_pos1, peso_pos2, peso_integrale])
% Pesi del 04/11 (set "D"): scelti per avere PM >= 45 deg e GM >= 6 dB con il filtro di Kalman
% (sezione 7). I pesi precedenti (prova LQRcol_KBF_r02 del 29/10) davano solo PM 31.9 deg, GM 5.3 dB:
%   dV1Max = 0.5, dUMax = 0.25, dF = 0.01 N (gli altri valori sono invariati).
% Pesi normalizzati (regola di Bryson, come MainEs1/MainEs2 del prof):
% Q_ii = 1/(valore massimo accettabile)^2,  R_lqr = 1/(u massimo)^2
dV1Max  = 0.2;    % [m/s]  velocità massa 1    (prima 0.5: piu' smorzamento sul carrello 1)
dV2Max  = 5;      % [m/s]  velocità massa 2
dX1Max  = 0.015;  % [m]    posizione massa 1
dX2Max  = 0.05;   % [m]    posizione massa 2
dIntMax = 0.001;  % [m*s]  integrale dell'errore
dUMax   = 0.08;   % [-]    comando u (duty cycle, -1..1)    (prima 0.25: guadagni meno aggressivi)
Q = diag(1 ./ [dV1Max, dV2Max, dX1Max, dX2Max, dIntMax].^2);
R_lqr = 1 / dUMax^2; % Peso sullo sforzo di controllo (duty cycle u). NON chiamarlo R: R è la resistenza di armatura

% % Discretizzo il sistema AUMENTATO (5 stati)
% sys_aug_d = c2d(ss(A_aug, B_aug, eye(5), zeros(5,1)), 0.01, 'zoh');
% 
% % Calcolo LQR discreto con i pesi corretti
% K_aug = dlqr(sys_aug_d.A, sys_aug_d.B, Q, R_lqr);

K_aug = lqrd(A_aug,B_aug, Q, R_lqr, Ts);

% Aggiorno i guadagni separati in Workspace per Simulink
K_pp = K_aug(1:4); 
K_i = -K_aug(5);

 

fprintf('\n--- Parametri LQR con Integratore ---\n');
fprintf('K_vel1 = %.4f, K_vel2 = %.4f\n', K_pp(1), K_pp(2));
fprintf('K_pos1 = %.4f, K_pos2 = %.4f\n', K_pp(3), K_pp(4));
fprintf('K_int  = %.4f\n', K_i);



%% 5) Simulazione Temporale Ideale (LQR con Integratore)

% Matrici del sistema a ciclo chiuso usando il sistema aumentato
A_cl = A_aug - B_aug * K_aug;

% Il riferimento entra nell'integratore (quinta riga) e, tramite il feedforward K_ff,
% direttamente nel comando u (come nel modello Simulink: blocco K_ff = 1/dcgain(Gp1))
K_ff = 1/dcgain(Gp1);
%K_ff = 1;
B_cl = [B*K_ff; 1]; 

% Uscita a ciclo chiuso: vogliamo osservare entrambe le posizioni
C_cl = [C_pos, zeros(2, 1)]; % Aggiunge una colonna di zeri per l'integratore

% Anche la matrice D deve avere 2 righe, poiché abbiamo 2 uscite (pos1 e pos2)
D_cl = [0; 0];

% Creazione del sistema State-Space a ciclo chiuso
sys_cl = ss(A_cl, B_cl, C_cl, D_cl);

% Target: Spostamento di 10 mm (0.01 metri)
target_pos = 0.01; % [m]

% Vettore dei tempi (da 0 a 1 secondo, con passo di 1 ms)
t = (0:0.001:1)';

% Segnale di riferimento
r = target_pos * ones(size(t));

% Simulazione temporale della posizione e degli stati
[y, t_out, x_out] = lsim(sys_cl, r, t);


% Calcolo sforzo di controllo CORRETTO con integratore per 5 stati:
% u = -K_pp * x - K_int * stato_integrale + K_ff * r
u = -x_out(:, 1:4) * K_pp' - x_out(:, 5) * K_aug(5) + K_ff * r;

% Convertiamo il Duty Cycle in Tensione (Volt) per il grafico
Vm = Vdc * u; 

% --- Plot dei Risultati Temporali ---
FigTag_Time = figure;

% 1. Grafico della Posizione
subplot(2,1,1);
plot(t_out, y(:, 1) * 1000, 'b', 'LineWidth', 2); hold on;   % Massa 1 (controllata)
plot(t_out, y(:, 2) * 1000, 'g--', 'LineWidth', 1.5);        % Massa 2 per confronto
yline(target_pos * 1000, 'r--', 'LineWidth', 1.5);
title('Risposta al Gradino (LQR Collocato) - Traiettoria Ideale');
ylabel('Posizione [mm]', 'Interpreter', 'latex');
grid on;
legend('Posizione $x_1(t)$ (controllata)', 'Posizione $x_2(t)$', 'Target (10 mm)', 'Interpreter', 'latex', 'Location', 'Southeast');
set(gca, 'FontSize', 14, 'TickLabelInterpreter', 'latex');

% 2. Grafico della Tensione Motore
subplot(2,1,2);
plot(t_out, Vm, 'k', 'LineWidth', 1.5); hold on;
% Disegniamo i limiti fisici massimi del banchetto (12V reali)
yline(12, 'r--', 'V_{max} (12V)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
yline(-12, 'r--', 'V_{min} (-12V)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
title('Sforzo di Controllo - Tensione Motore');
ylabel('$V_m$ [V]', 'Interpreter', 'latex');
xlabel('Tempo [s]', 'Interpreter', 'latex');
grid on;
set(gca, 'FontSize', 14, 'TickLabelInterpreter', 'latex');


%% --- Sintesi del Filtro di Kalman (KBF) DISCRETO ---

% 1. Discretizziamo PRIMA la fisica nuda (senza filtro)
sys_p_d = c2d(ss(A, B, C_pos, zeros(2,1)), 0.01, 'zoh');
Ad = sys_p_d.A;
Bd = sys_p_d.B;

% 2. Definisci le matrici di covarianza
G  = [1/m1 0; 0 1/m2; 0 0; 0 0];
dF = 0.03;                                     % [N] forza di disturbo (prima 0.01; resta sotto l'attrito
                                               %     di Coulomb identificato, Fc1 = 0.244 N)
Qk = G*diag([dF^2, dF^2])*G' * 0.01^2;         % 0.01 = Ts
Rk = diag([1/221570, 1/221230].^2 / 12);       % quantizzazione encoder

% 3. Calcolo del guadagno risolvendo l'Equazione di Riccati DISCRETA (dare)
[P_obs, poles_obs, Ko_trans] = dare(Ad', C_pos', Qk, Rk);
Ko = Ko_trans'; % Matrice di guadagno dell'osservatore (4x2)

% 4. Creazione diretta delle matrici per il blocco Simulink
A_kbf_d = Ad - Ko * C_pos;
B_kbf_d = [Bd, Ko];
%% 6) Analisi in Frequenza del Sistema Controllato (Ciclo Chiuso)

% 1. Mappa Poli-Zeri (poli del sistema controllato con LQR)
FigTag_PZ = figure;
pzmap(sys_cl);
title('Mappa Poli-Zeri (Sistema a Ciclo Chiuso)', 'Interpreter', 'latex');
grid on;


% 2. Bode Plot del Ciclo Chiuso (Target -> Posizione)
FigTag_BodeCL = figure;

[Mag_cl, Phase_cl] = bode(sys_cl, w);
% Mag_cl ora è 2x1x1000 (2 uscite: pos1 e pos2). Squeeze lo fa diventare 2x1000
Mag_cl = squeeze(Mag_cl); 
Phase_cl = squeeze(Phase_cl);

% Subplot Magnitudo
ax_cl1 = subplot(2,1,1);
semilogx(w, 20*log10(Mag_cl(1,:)), 'b', 'LineWidth', 2); hold on;
semilogx(w, 20*log10(Mag_cl(2,:)), 'g', 'LineWidth', 2);
% Aggiungiamo la linea dello 0 dB (inseguimento perfetto, in/out = 1)
yline(0, 'k--', '0 dB (Inseguimento Perfetto)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
grid on;
title('Bode Plot Ciclo Chiuso: Riferimento Target $\rightarrow$ Posizione', 'Interpreter', 'latex');
ylabel('Magnitudo [dB]', 'Interpreter', 'latex');
legend('Massa 1 ($x_1/r$)', 'Massa 2 ($x_2/r$)', 'Interpreter', 'latex', 'Location', 'SouthWest');
ax_cl1.FontSize = 14;
ax_cl1.TickLabelInterpreter = 'latex';

% Subplot Fase
ax_cl2 = subplot(2,1,2);
semilogx(w, Phase_cl(1,:), 'b', 'LineWidth', 2); hold on;
semilogx(w, Phase_cl(2,:), 'g', 'LineWidth', 2);
grid on;
xlabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
ylabel('Fase [deg]', 'Interpreter', 'latex');
ax_cl2.FontSize = 14;
ax_cl2.TickLabelInterpreter = 'latex';

% 3. Bode Plot "Classico" del Guadagno di Anello L(s)
% ATTENZIONE: modello continuo, senza ritardo e con velocità misurata: margini IDEALI
% (per un LQR sono sempre PM >= 60 gradi). I margini realistici sono quelli della sezione 7.
FigTag_Loop = figure;

% Costruiamo il sistema del Guadagno di Anello (Loop Gain) tagliato in u
% A e B rimangono quelle del sistema aumentato
% La matrice C diventa semplicemente il vettore dei guadagni K_aug
% La matrice D è 0
sys_L = ss(A_aug, B_aug, K_aug, 0);

% Usiamo il comando 'margin' che plotta il Bode normale e calcola i margini
margin(sys_L);
grid on;
title('Guadagno di Anello L(s) continuo, senza ritardo (margini ideali)', 'Interpreter', 'latex');

%% 7) Margini al banco CON il filtro di Kalman (anello tagliato all'ingresso del motore)
% Il controllore e' quello del modello Simulink: filtro KBF discreto (A_kbf_d, B_kbf_d) che stima
% le velocita', guadagno -K_pp sullo stato stimato e integrale dell'errore (K_i, Eulero in avanti).
% La velocita' NON e' calcolata derivando la posizione: la stima il filtro.
% nd = 0: motore senza ritardo (modello di progetto); nd = 1: un campione di ritardo (caso peggiore,
% verifica di robustezza). Il riferimento non influisce sui margini (K_ff e' fuori dall'anello).
z   = tf('z', Ts);
itr = find(C_track(3:4));            % carrello inseguito: 1 = x1 (collocato), 2 = x2 (non collocato)
sel = zeros(1, 2);  sel(itr) = 1;    % posizione su cui agisce l'integrale
Iz  = Ts/(z - 1);                    % Discrete-Time Integrator (Eulero in avanti, come nel modello)
H   = ss(A_kbf_d, B_kbf_d, eye(4), zeros(4, 3), Ts);  % filtro: [u; x1; x2] -> xhat
Hu  = H(:, 1);   Hy = H(:, 2:3);
Gz  = c2d(ss(A, B, C_pos, 0), Ts, 'zoh');             % impianto: u -> [x1; x2]

usaUD = false;                       % true = filtro con lo Unit Delay sul suo ingresso u (come nei modelli fino al 04/11)
if usaUD, d = 1/z; else, d = 1; end

for nd = [0 1]
    Cy = (-K_pp*Hy - K_i*Iz*sel) / (1 + K_pp*Hu*d);   % controllore completo: u = Cy*[x1; x2]
    L  = -Cy*Gz / z^nd;                               % guadagno d'anello tagliato in u
    [Gm, Pm, ~, Wcp] = margin(L);
    fprintf('LQG, ritardo %d campioni: stabile = %d, PM = %.1f deg a %.1f Hz, GM = %.1f dB\n', ...
        nd, isstable(feedback(L, 1)), Pm, Wcp/2/pi, 20*log10(Gm));
    figure; margin(L); grid on
    title(sprintf('Guadagno d''anello LQG (filtro di Kalman), ritardo %d campioni', nd));
end
