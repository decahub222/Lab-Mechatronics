%% Script per simulare Simulink e plottare i risultati
% Assicurati di aver fatto girare prima il tuo file LQR (es. LQRKBF_Collocata_Traiettoria_3.m)
% in modo che tutte le matrici, i parametri e 'Rif_Simulink' siano caricati nel Workspace.

clc; close all;

% 1. Definisci il nome del modello Simulink da simulare
model_name = 'LQR_NonCollocatoTraiettoria_VM'; % Modello 2 (Banchetto Virtuale)

% 2. Esegui la simulazione
fprintf('Avvio simulazione del modello "%s"...\n', model_name);
out = sim(model_name);
fprintf('Simulazione completata. Generazione grafici...\n');

% 3. Estrazione dei dati misurati (dai blocchi "To Workspace")
t_sim = out.x1_log.Time;
x1_mm = out.x1_log.Data * 1000;
x2_mm = out.x2_log.Data * 1000;

Vdc = 24; 
Vm_sim = out.u_log.Data * Vdc;

% % 4. Estrazione del Riferimento (dal Workspace di MATLAB)
% % Struttura Rif_Simulink: [t_traj, v1_ref, v2_ref, x1_ref, x2_ref, u_ff]
% t_ref = Rif_Simulink(:, 1);
% x1_ref_mm = Rif_Simulink(:, 4) * 1000; % Rif calcolato per la Massa 1 (spinge/tira)
% x2_ref_mm = Rif_Simulink(:, 5) * 1000; % Rif primario desiderato per la Massa 2 (Target)

% Estrazione dati dall'oggetto timeseries
t_ref      = Rif_Simulink.Time;             % Il tempo ora si estrae così
v1_ref     = Rif_Simulink.Data(:, 1);       % Velocità massa 1
v2_ref     = Rif_Simulink.Data(:, 2);       % Velocità massa 2
x1_ref_mm  = Rif_Simulink.Data(:, 3) * 1000; % Posizione massa 1 (ex colonna 4)
x2_ref_mm  = Rif_Simulink.Data(:, 4) * 1000; % Posizione massa 2 (ex colonna 5)
u_ff       = Rif_Simulink.Data(:, 5);       % Feedforward tensione (ex colonna 6)

% =========================================================================
% --- 5. Creazione dei Plot Sovrapposti ---
% =========================================================================

FigTag_Simulink = figure('Name', 'Tracking Traiettoria Non Collocata', 'Color', 'w');

% --- Subplot 1: Grafico della Posizione e Tracking ---
subplot(2,1,1);

% Plotta il Riferimento Desiderato per la MASSA 2 (il nostro vero target)
plot(t_ref, x2_ref_mm, 'g', 'LineWidth', 2, 'DisplayName', 'Target Desiderato (Massa 2)'); hold on;

% Plotta la posizione misurata della MASSA 2 (dovrebbe sovrapporsi al verde)
plot(t_sim, x2_mm, 'b', 'LineWidth', 2, 'DisplayName', 'Posizione $x_2(t)$ (Controllata)');   


title('\textbf{Inseguimento Traiettoria Non Collocato (Target su $x_2$)}', 'Interpreter', 'latex');
ylabel('Posizione [mm]', 'Interpreter', 'latex');
grid on;
legend('Interpreter', 'latex', 'Location', 'SouthEast', 'NumColumns', 2); % 2 colonne per non coprire il grafico
set(gca, 'FontSize', 14, 'TickLabelInterpreter', 'latex');
xlim([0, max(t_sim)]);

% --- Subplot 2: Grafico della Tensione Motore ---
subplot(2,1,2);
plot(t_sim, Vm_sim, 'k', 'LineWidth', 1.5); hold on;

% Limiti fisici del banchetto (12V)
yline(12, 'r--', 'V_{max} (12V)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
yline(-12, 'r--', 'V_{min} (-12V)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');

title('\textbf{Sforzo di Controllo Complessivo ($u_{ff} + u_{lqr}$)}', 'Interpreter', 'latex');
ylabel('$V_m$ [V]', 'Interpreter', 'latex');
xlabel('Tempo [s]', 'Interpreter', 'latex');
grid on;

% Fissa i limiti Y per far vedere bene la saturazione a +/- 12V
ylim([-15 15]); 
xlim([0, max(t_sim)]);
set(gca, 'FontSize', 14, 'TickLabelInterpreter', 'latex');