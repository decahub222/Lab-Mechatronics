%% Script per simulare Simulink e plottare i risultati
% Assicurati di aver fatto girare prima il tuo file LQR (es. LQR_CollocatoKBF.m)
% in modo che tutte le matrici e i parametri siano caricati nel Workspace.

clc; close all;

% 1. Definisci il nome del modello Simulink da simulare
% Togli il commento dal modello che vuoi usare:
 model_name = 'LQR_Collocato_NoKalmanVM'; % Modello 2 (Banchetto Virtuale)

% 2. Esegui la simulazione
fprintf('Avvio simulazione del modello "%s"...\n', model_name);
out = sim(model_name);
fprintf('Simulazione completata. Generazione grafici...\n');

% 3. Estrazione dei dati (dai blocchi "To Workspace")
% Estraiamo il vettore tempo (i tempi sono uguali per tutti i segnali)
t_sim = out.x1_log.Time;

% Estraiamo le posizioni e le convertiamo in millimetri (* 1000)
x1_mm = out.x1_log.Data * 1000;
x2_mm = out.x2_log.Data * 1000;

% Estraiamo lo sforzo di controllo (Duty Cycle) e lo convertiamo in Volt (* Vdc)
Vdc = 24; 
Vm_sim = out.u_log.Data * Vdc;

% Definiamo il target (che in Simulink è impostato a 0.01 m, quindi 10 mm)
target_pos_mm = 10; 

% =========================================================================
% --- 4. Creazione dei Plot (Stile GIO_Corretto) ---
% =========================================================================

FigTag_Simulink = figure('Name', 'Risultati Simulink', 'Color', 'w');

% --- Subplot 1: Grafico della Posizione ---
subplot(2,1,1);
plot(t_sim, x1_mm, 'b', 'LineWidth', 2); hold on;   % Massa 1
plot(t_sim, x2_mm, 'g--', 'LineWidth', 1.5);        % Massa 2
yline(target_pos_mm, 'r--', 'LineWidth', 1.5);      % Target

title('\textbf{Risposta al Gradino (Da Simulink) - LQR + Kalman}', 'Interpreter', 'latex');
ylabel('Posizione [mm]', 'Interpreter', 'latex');
grid on;
legend('Posizione $x_1(t)$ (controllata)', 'Posizione $x_2(t)$', 'Target (10 mm)', ...
    'Interpreter', 'latex', 'Location', 'Southeast');
set(gca, 'FontSize', 14, 'TickLabelInterpreter', 'latex');
xlim([0, max(t_sim)]);

% --- Subplot 2: Grafico della Tensione Motore ---
subplot(2,1,2);
plot(t_sim, Vm_sim, 'k', 'LineWidth', 1.5); hold on;

% Limiti fisici del banchetto (12V)
yline(12, 'r--', 'V_{max} (12V)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
yline(-12, 'r--', 'V_{min} (-12V)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');

title('\textbf{Sforzo di Controllo - Tensione Motore}', 'Interpreter', 'latex');
ylabel('$V_m$ [V]', 'Interpreter', 'latex');
xlabel('Tempo [s]', 'Interpreter', 'latex');
grid on;

% Fissa i limiti Y per far vedere bene la saturazione a +/- 12V
ylim([-15 15]); 
xlim([0, max(t_sim)]);
set(gca, 'FontSize', 14, 'TickLabelInterpreter', 'latex');