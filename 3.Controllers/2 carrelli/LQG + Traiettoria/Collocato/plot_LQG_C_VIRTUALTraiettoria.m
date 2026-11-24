%% Script per simulare Simulink e plottare i risultati (Caso COLLOCATO)
clc; close all;

% 1. Definisci il nome del modello Simulink da simulare
% (Assicurati che il nome sia corretto se hai rinominato il file Simulink)
model_name = 'LQR_CollocatoTraiettoria_VM'; 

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

% 4. Estrazione dati dall'oggetto timeseries (Riferimenti)
t_ref      = Rif_Simulink.Time;             
v1_ref     = Rif_Simulink.Data(:, 1);       
v2_ref     = Rif_Simulink.Data(:, 2);       
x1_ref_mm  = Rif_Simulink.Data(:, 3) * 1000; 
x2_ref_mm  = Rif_Simulink.Data(:, 4) * 1000; 
u_ff       = Rif_Simulink.Data(:, 5);       

% =========================================================================
% --- 5. Creazione dei Plot Sovrapposti ---
% =========================================================================

FigTag_Simulink = figure('Name', 'Tracking Traiettoria Collocata', 'Color', 'w');

% --- Subplot 1: Grafico della Posizione e Tracking ---
subplot(2,1,1);

% Plotta il Riferimento Desiderato per la MASSA 1 (Target Master)
plot(t_ref, x1_ref_mm, 'g', 'LineWidth', 2, 'DisplayName', 'Target Desiderato (Massa 1)'); hold on;

% Plotta la posizione misurata della MASSA 1 (dovrebbe sovrapporsi al verde)
plot(t_sim, x1_mm, 'b', 'LineWidth', 2, 'DisplayName', 'Posizione $x_1(t)$ (Controllata)');   

% (Opzionale) Plotta anche la Massa 2 per vedere come segue passivamente
plot(t_sim, x2_mm, 'k--', 'LineWidth', 1, 'DisplayName', 'Posizione $x_2(t)$ (Slave passivo)');

title('\textbf{Inseguimento Traiettoria Collocato (Target su $x_1$)}', 'Interpreter', 'latex');
ylabel('Posizione [mm]', 'Interpreter', 'latex');
grid on;
legend('Interpreter', 'latex', 'Location', 'SouthEast', 'NumColumns', 3);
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