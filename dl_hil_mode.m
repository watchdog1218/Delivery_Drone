function dl_hil_mode(mode)
% dl_hil_mode('hil') : comment out EVERY block tagged SIM_ONLY and enable the HIL interface placeholder
% dl_hil_mode('sim') : restore the simulation blocks and comment out the HIL interface
mdl = 'DroneDelivery';
if ~bdIsLoaded(mdl), load_system(mdl); end
simB = find_system(mdl, 'SearchDepth', 1, 'IncludeCommented', 'on', 'Tag', 'SIM_ONLY');
hilB = find_system(mdl, 'SearchDepth', 1, 'IncludeCommented', 'on', 'Tag', 'HIL_ONLY');
switch lower(mode)
    case 'hil', sCom = 'on';  hCom = 'off';
    case 'sim', sCom = 'off'; hCom = 'on';
    otherwise, error('dl_hil_mode: use sim or hil');
end
for k = 1:numel(hilB), set_param(hilB{k}, 'Commented', hCom); end
for k = 1:numel(simB), set_param(simB{k}, 'Commented', sCom); end
fprintf('%s mode: %d simulation blocks commented=%s, HIL interface commented=%s\n', upper(mode), numel(simB), sCom, hCom);
end
