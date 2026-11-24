%% Comando a gradini del motore
cartellaScript = fileparts(mfilename('fullpath'));
fileDati = fullfile(cartellaScript, '..', 'Parametri elettrici', 'uStair.mat');
dati = load(fileDati, 'uStair');
u = dati.uStair(:);

tHold = 3;  % [s] durata di ciascun livello nello script elettrico
t = (0:numel(u)).' * tHold;

figure('Name', 'Comando a gradini', 'Color', 'w', ...
       'Units', 'pixels', 'Position', [100 100 800 600]);
stairs(t, [u; u(end)], 'LineWidth', 2, 'DisplayName', 'Comando u(t)');
xlim([0 t(end)]);
grid on;
box on;
set(gca, 'FontSize', 13);
xlabel('Tempo [s]');
ylabel('Duty cycle u [-]');
legend('Location', 'northeast', 'FontSize', 12);
