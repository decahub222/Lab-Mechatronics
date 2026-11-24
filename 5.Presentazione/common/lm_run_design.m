function ws = lm_run_design(scriptFile)
%LM_RUN_DESIGN Runs a design script in an isolated workspace and returns its variables as a struct.
%   ws = lm_run_design(fullPathOfScript)
%   The script is evaluated with eval(fileread(..)) from its own folder, so that a Simulink model
%   with the same name (e.g. PolePlacement_2masse.m / .slx) does not shadow it. Figures opened by
%   the script are closed, figures that were already open are kept (clc/clear/close all inside the
%   script only act on this function's workspace and on hidden figures).

if ~isfile(scriptFile), error('lm_run_design: design script not found: %s', scriptFile); end
lmOld__  = get(0, 'DefaultFigureVisible');
lmFigs__ = findall(0, 'Type', 'figure');
lmHv__   = get(lmFigs__, 'HandleVisibility');
set(lmFigs__, 'HandleVisibility', 'off');            % protect open figures from "close all"
set(0, 'DefaultFigureVisible', 'off');
lmDir__ = pwd;
lmS__   = struct('file', scriptFile, 'old', lmOld__, 'figs', lmFigs__, 'dir', lmDir__);
lmS__.hv = lmHv__;
setappdata(0, 'lm_run_design_state', lmS__);
try
    cd(fileparts(scriptFile));
    evalc('eval(fileread(getfield(getappdata(0, ''lm_run_design_state''), ''file'')))');
catch lmErr__
    lm_restore();
    rethrow(lmErr__);
end
lmV__ = who;
ws = struct();
for lmI__ = 1:numel(lmV__)
    if ~endsWith(lmV__{lmI__}, '__'), ws.(lmV__{lmI__}) = eval(lmV__{lmI__}); end
end
lm_restore();
end

function lm_restore()
s = getappdata(0, 'lm_run_design_state');
newFigs = setdiff(findall(0, 'Type', 'figure'), s.figs);
close(newFigs);
set(0, 'DefaultFigureVisible', s.old);
if ~isempty(s.figs)
    if ischar(s.hv), s.hv = {s.hv}; end
    for i = 1:numel(s.figs)
        if isvalid(s.figs(i)), set(s.figs(i), 'HandleVisibility', s.hv{i}); end
    end
end
cd(s.dir);
rmappdata(0, 'lm_run_design_state');
end
