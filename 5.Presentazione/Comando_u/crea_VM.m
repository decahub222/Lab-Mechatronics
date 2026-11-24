function newFile = crea_VM(realRel, newName)
%CREA_VM Builds a 2-carriage virtual model from a bench model of the repository.
%   newFile = crea_VM(realRel, newName)
%   realRel  bench model (*_Real.slx or equivalent), path relative to 3.Controllers
%   newName  name of the new model, saved in a temporary folder outside the repository (lm_paths: P.vm)
%
% Same recipe as the *_VM models of the repository: copy of the bench model in which the hardware
% subsystem "Banchetto Reale" is replaced by the "Banchetto Virtuale" of
% 3.Controllers/2 carrelli/LQR/Collocato/LQR_Collocato_VM.slx (2-carriage bench: nonlinear model
% with Coulomb friction and brush drop, one-sample delay, encoder quantization and noise).
% The controller blocks are not touched; the original models are not modified.
% Only files of the repository are used.
%
% Used for:
%   LQR 2 carriages non-collocated: crea_VM(fullfile('2 carrelli','LQR','Non Collocato','LQR_NonCollocato_Real.slx'), 'LQR_NonCollocato_VM')
%   Pole placement 2 carriages:     crea_VM(fullfile('2 carrelli','Pole Placement','PolePlacement_2masse.slx'), 'PolePlacement_2masse_VMrepo')
%   (PolePlacement_2masse_VM.slx of the repository cannot be simulated: its virtual bench has no
%   unit delay and Simulink stops on an algebraic loop.)
% sim_vm.m calls this function automatically when the model does not exist yet.

here = fileparts(mfilename('fullpath'));
addpath(fullfile(fileparts(here), 'common'));
P = lm_paths();
srcReal = fullfile(P.controllers, realRel);
srcVM   = fullfile(P.controllers, '2 carrelli', 'LQR', 'Collocato', 'LQR_Collocato_VM.slx');
if ~isfolder(P.vm), mkdir(P.vm); end
newFile = fullfile(P.vm, [newName '.slx']);

[~, mReal] = fileparts(srcReal);  [~, mVM] = fileparts(srcVM);
for m = {newName, mReal, mVM}
    if bdIsLoaded(m{1}), close_system(m{1}, 0); end
end
load_system(srcReal);
load_system(srcVM);
save_system(mReal, newFile);                   % copy with the new name (the original file is untouched)
close_system(mReal, 0);
load_system(newFile);

br = [newName '/Banchetto Reale'];
pc = get_param(br, 'PortConnectivity');
pos = get_param(br, 'Position');
src = pc(1).SrcBlock;  srcPort = pc(1).SrcPort;                 % input u (from Saturation)
srcName = get_param(src, 'Name');
outNames = {};  dst = {};
isOut = arrayfun(@(q) isempty(q.SrcBlock), pc(:)');              % outports have no source
ob = find_system(br, 'SearchDepth', 1, 'BlockType', 'Outport');
for i = 1:numel(ob)
    k  = str2double(get_param(ob{i}, 'Port'));
    pk = pc(strcmp({pc.Type}, num2str(k)) & isOut);
    outNames{k} = get_param(ob{i}, 'Name'); %#ok<AGROW>
    dst{k} = {}; %#ok<AGROW>
    if ~isempty(pk)
        for d = 1:numel(pk(1).DstBlock)
            dst{k}{end+1} = {get_param(pk(1).DstBlock(d), 'Name'), pk(1).DstPort(d) + 1};
        end
    end
end

% Delete the hardware subsystem and its lines
lh = get_param(br, 'LineHandles');
delete_line([lh.Inport(lh.Inport > 0), lh.Outport(lh.Outport > 0)]);
delete_block(br);

% Insert the virtual bench of the collocated LQR VM in the same place
bv = [newName '/Banchetto Virtuale'];
add_block([mVM '/Banchetto Virtuale'], bv, 'Position', pos);
add_line(newName, sprintf('%s/%d', srcName, srcPort + 1), 'Banchetto Virtuale/1', 'autorouting', 'on');
ovb = find_system(bv, 'SearchDepth', 1, 'BlockType', 'Outport');
for i = 1:numel(ovb)
    nm = get_param(ovb{i}, 'Name');  kv = str2double(get_param(ovb{i}, 'Port'));
    kr = find(strcmp(outNames, nm));
    if isempty(kr), continue; end
    for d = 1:numel(dst{kr})
        add_line(newName, sprintf('Banchetto Virtuale/%d', kv), sprintf('%s/%d', dst{kr}{d}{1}, dst{kr}{d}{2}), ...
                 'autorouting', 'on');
    end
end
set_param(newName, 'SimulationMode', 'normal');
save_system(newName, newFile);
close_system(newName, 0);
close_system(mVM, 0);
fprintf('Virtual model created: %s\n', newFile);
end
