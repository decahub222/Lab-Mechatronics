function P = lm_paths()
%LM_PATHS Folders used by the presentation scripts (all derived from this file's location).
%   P.repo        repository root (the folder that contains 3.Controllers)
%   P.controllers 3.Controllers
%   P.pres        5.Presentazione
%   P.u           5.Presentazione/Comando_u
%   P.tf          5.Presentazione/Funzioni_trasferimento
%   P.vm          temporary folder (outside the repository) for generated models and Simulink caches

P.common      = fileparts(mfilename('fullpath'));
P.pres        = fileparts(P.common);
P.repo        = fileparts(P.pres);
P.controllers = fullfile(P.repo, '3.Controllers');
P.u           = fullfile(P.pres, 'Comando_u');
P.tf          = fullfile(P.pres, 'Funzioni_trasferimento');
% Virtual models built by Comando_u/crea_VM.m and Simulink cache files: OUTSIDE the repository
% (temporary folder of the PC), so that the repository only holds the scripts and the figures.
P.vm          = fullfile(tempdir, 'LM_Presentazione_VM');
if ~isfolder(P.controllers)
    error('lm_paths: 3.Controllers not found next to 5.Presentazione (%s).', P.repo);
end
end
