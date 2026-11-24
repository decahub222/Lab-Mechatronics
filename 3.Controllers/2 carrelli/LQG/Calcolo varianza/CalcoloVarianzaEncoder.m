%% Script per Analisi Varianza Encoder da Simulink (Motore Fermo)
% NOTA: Assicurati di aver eseguito prima il tuo script "LQR_CollocatoNOKalman.m" 
% per caricare le matrici nel Workspace, e di aver messo il Target a 0 su Simulink.

clc; close all;

% =========================================================================
% 1. ESECUZIONE SIMULINK ED ESTRAZIONE DATI
% =========================================================================
% Inserisci qui il nome esatto del tuo file Simulink (senza .slx)
%model_name = 'LQR_Collocato_GIO_Kalman_filter_twinFric'; 

% fprintf('Avvio acquisizione dati dal modello "%s"...\n', model_name);
% out = sim(model_name);
% fprintf('Acquisizione completata.\n');

% Estrazione del vettore tempo e dei dati di posizione [m]
t_sim  = x1_log.Time;
x1_sim = x1_log.Data;
x2_sim = x2_log.Data;
x1_sim = squeeze(x1_sim);
x2_sim = squeeze(x2_sim);
% =========================================================================
% 2. CALCOLO DELLA VARIANZA E DEVIAZIONE STANDARD
% =========================================================================
% La varianza calcolata qui è il valore che andrà sulla diagonale di R_k
var_x1 = var(x1_sim); 
var_x2 = var(x2_sim);

% Stampiamo i risultati in Command Window
fprintf('\n--- Risultati Test a Motore Fermo ---\n');
fprintf('Varianza encoder x1 (da usare in R_k(1,1)) : %e [m^2]\n', var_x1);
fprintf('Varianza encoder x2 (da usare in R_k(2,2)) : %e [m^2]\n', var_x2);
fprintf('Deviazione Standard x1 (RMS)             : %e [m]\n', sqrt(var_x1));
fprintf('Deviazione Standard x2 (RMS)             : %e [m]\n\n', sqrt(var_x2));

% =========================================================================
% 3. PLOT DELLE MISURAZIONI 
% =========================================================================
FigTag_Var = figure('Name', 'Analisi Rumore Encoder', 'Color', 'w');

% --- Plot Massa 1 ---
subplot(2,1,1);
% Plottiamo in millimetri (* 1000) per visualizzare bene i piccoli spostamenti
plot(t_sim, x1_sim * 1000, 'b', 'LineWidth', 1.5);
grid on;
title('\textbf{Rumore di Misura Massa 1 (Motore Fermo)}', 'Interpreter', 'latex');
ylabel('$x_1$ [mm]', 'Interpreter', 'latex');
% Inseriamo il valore della varianza direttamente nella legenda
legend(sprintf('Varianza: %.2e $m^2$', var_x1), 'Interpreter', 'latex', 'Location', 'Northeast');
set(gca, 'FontSize', 12, 'TickLabelInterpreter', 'latex');
xlim([0, max(t_sim)]);

% --- Plot Massa 2 ---
subplot(2,1,2);
plot(t_sim, x2_sim * 1000, 'g', 'LineWidth', 1.5);
grid on;
title('\textbf{Rumore di Misura Massa 2 (Motore Fermo)}', 'Interpreter', 'latex');
xlabel('Tempo [s]', 'Interpreter', 'latex');
ylabel('$x_2$ [mm]', 'Interpreter', 'latex');
legend(sprintf('Varianza: %.2e $m^2$', var_x2), 'Interpreter', 'latex', 'Location', 'Northeast');
set(gca, 'FontSize', 12, 'TickLabelInterpreter', 'latex');
xlim([0, max(t_sim)]);