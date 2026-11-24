% Pole Placement massa 1 molla 1
clc; clear; close all;

plot_base = false; % Metti a 'true' se vuoi vedere i Bode e il Root Locus del sistema NON controllato
%% Data
m1 = 0.709;     % [kg] Massa del carrello 1
c1 = 1.697;     % [Ns/m] Smorzamento viscoso meccanico
R = 0.698;      % [Ohm] Resistenza di armatura
Kf = 1.533;     % [N/A] Costante di forza
Kv = 1.477;     % [Vs/m] Costante di back-EMF
Vdc = 24;       % [V] Tensione di alimentazione

k = 306.4;      % [N/m] Rigidezza molla S1 

% Parametri equivalenti per il modello di controllo
cemf = (Kf * Kv) / R;   % [Ns/m] Smorzamento indotto dalla back-EMF
c_eq = c1 + cemf;       % [Ns/m] Smorzamento totale (meccanico + elettrico)
Kf_R = Kf / R;          % [N/V] Guadagno tensione-forza a bassa frequenza

%% Rappresentazione in state space e Transfer function

% si parte dall'equazione del sistema non ideale (in pratica quella del
% file di Gio ma scritta in modo diverso)

% Matrici del sistema (Stato: x = [velocità; posizione])
% Equazione: m1*x_ddot = -c_eq*x_dot - k*x + (Kf/R)*V_m
Ku = Vdc * Kf_R; % [N] Forza per unità di comando u
A = [-c_eq/m1, -k/m1; 1, 0];
B = [Ku/m1; 0];
C = [1, 0; 0, 1]; % Riga 1: vel [m/s], Riga 2: pos [m]
D = zeros(2,1);

% Calcolo dei poli a ciclo aperto (autovalori della matrice A)
omega = eig(A);

% Estrazione della Funzione di Trasferimento
[Num, Den] = ss2tf(A, B, C, D, 1);

Gv = tf(Num(1,:), Den); % Transfer Funct. per la velocità (s*X(s) / V_m(s))
Gp = tf(Num(2,:), Den); % Transfer Funct. per la posizione (X(s) / V_m(s))

%% Grafici
if plot_base
% 1. Root Locus (con controllore proporzionale Kp):
FigTag1 = figure;
ax = axes;
% La funzione rlocus calcola automaticamente i rami per Kp da 0 a infinito
rlocus(Gp); 
title('Root Locus - Variazione del guadagno proporzionale Kp')
ax.FontSize = 16;
ax.TickLabelInterpreter = 'LaTex';
grid on;


% 2. Definiamo un vettore di frequenze (da 10^-1 a 10^2 Hz)
f = logspace(-1, 2, 1000); % Frequenze in Hz
w = 2*pi*f;                % Pulsazioni in rad/s

% 3. Bode Plot della Posizione (Gp)

FigTag3 = figure;
[Mag_p, Phase_p] = bode(Gp, w);
Mag_p = squeeze(Mag_p);
Phase_p = squeeze(Phase_p);

ax3 = subplot(2,1,1);
h3 = semilogx(w, 20*log10(Mag_p)); grid on;
h3.LineWidth = 1.5;
h3.Color = 'k';
ax3.FontSize = 16;
ax3.TickLabelInterpreter = 'LaTex';
ylabel('$\left|\frac{x_1}{V_m}\right|$ [dB]', 'Interpreter', 'LaTex')
title('Bode Plot: Posizione')

ax4 = subplot(2,1,2);
h4 = semilogx(w, Phase_p); grid on;
h4.LineWidth = 1.5;
h4.Color = 'k';
ax4.FontSize = 16;
ax4.TickLabelInterpreter = 'LaTex';
xlabel('$f$ [Rad/s]', 'Interpreter', 'LaTex')
ylabel('$\angle\frac{x_1}{V_m}$ [deg]', 'Interpreter', 'LaTex')

end

%% 4. Sintesi del Controllore con Pole Placement + Azione Integrale

% 1. Creazione del Sistema Aumentato (aggiungiamo l'integrale dell'errore)
C_pos = C(2, :); % Estraiamo solo la riga relativa alla posizione

% Le nuove matrici includono un terzo stato fittizio (l'integrale)
% la cui derivata è pari all'errore (riferimento - posizione)
A_aug = [A, zeros(2,1); 
        -C_pos, 0];       
B_aug = [B; 0];

% 2. Definizione dei Target per i TRE poli (2 fisici + 1 per l'integratore)
omega_n = 18;  
zeta = 0.6;    

% Poli dominanti complessi coniugati (definiscono la dinamica principale)
p1 = -zeta * omega_n + 1i * omega_n * sqrt(1 - zeta^2);
p2 = -zeta * omega_n - 1i * omega_n * sqrt(1 - zeta^2);

% Terzo polo (integratore). Più è distante dall'origine, più l'integratore è aggressivo
p3 = -12; 

P_des_aug = [p1; p2; p3];

% 3. Calcolo dei guadagni aumentati
% u = -K_pp*x + K_i * \int(errore)
K_aug = place(A_aug, B_aug, P_des_aug);

% Separazione dei guadagni per comodità
K_pp = K_aug(1:2); % Guadagni proporzionali su velocità e posizione
K_i = -K_aug(3);   % Guadagno integrale (cambiato di segno per la convenzione di reazione negativa)

fprintf('\n--- Parametri Pole Placement con Integratore ---\n');
fprintf('K_vel = %.4f, K_pos = %.4f, K_int = %.4f\n', K_pp(1), K_pp(2), K_i);
%% 6. Simulazione Temporale Ideale (Pole Placement con Integratore)

% Matrici del sistema a ciclo chiuso usando il sistema aumentato
A_cl = A_aug - B_aug * K_aug;

% Il segnale di riferimento (target) entra unicamente nell'integratore (terza riga)
B_cl = [0; 0; 1]; 
C_cl = [C_pos, 0]; % Uscita: solo la posizione
D_cl = 0;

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

% Calcolo sforzo di controllo CORRETTO con integratore:
% u = -K_vel*vel - K_pos*pos - K_int*stato_integrale
% Nota: x_out(:, 1:2) contiene vel e pos. x_out(:, 3) contiene lo stato integrale.
u = -x_out(:, 1:2) * K_pp' - x_out(:, 3) * K_aug(3);

% Convertiamo il Duty Cycle in Tensione (Volt) per il grafico
Vm = Vdc * u; 

% --- Plot dei Risultati Temporali ---
FigTag_Time = figure;

% 1. Grafico della Posizione
subplot(2,1,1);
plot(t_out, y * 1000, 'b', 'LineWidth', 2); hold on;
yline(target_pos * 1000, 'r--', 'LineWidth', 1.5);
title('Risposta al Gradino (Pole Placement con Integratore) - Traiettoria Ideale');
ylabel('Posizione [mm]', 'Interpreter', 'latex');
grid on;
legend('Posizione $x_1(t)$', 'Target (10 mm)', 'Interpreter', 'latex', 'Location', 'Southeast');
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

%% 7) Verifica dei margini come al banco (Ts = 0.01, un campione di ritardo, velocita' stimata)
Ts = 0.01;  z = tf('z', Ts);
nq = size(C_pos, 1);                                 % posizioni misurate (1 o 2)
Gz = tf(c2d(ss(A, B, C_pos, 0), Ts, 'zoh')) / z;     % u -> posizioni, + un campione di ritardo calcolo
Dz = (z - 1)/(Ts*z);                                 % velocita' stimata (differenza all'indietro)
Iz = Ts/2*(z + 1)/(z - 1);                           % integrale (Tustin)
Kvel = K_aug(1:nq);  Kpos = K_aug(nq+1:2*nq);  Kint = K_aug(end);
if exist('C_track', 'var'), itr = find(C_track(nq+1:2*nq)); else, itr = 1; end
Cz = Kvel*Dz + Kpos;                                 % azione su ogni posizione (u = -Cz*x)
Cz(itr) = Cz(itr) - Kint*Iz;                         % integrale sulla posizione inseguita
Lz = Cz*Gz;                                          % funzione d'anello tagliata in u
[Gm, Pm, Wcg, Wcp] = margin(Lz);
fprintf('Al banco: stabile = %d, PM = %.1f deg a %.1f rad/s, GM = %.1f dB\n', ...
    isstable(feedback(Lz, 1)), Pm, Wcp, 20*log10(Gm));
figure; margin(Lz); grid on