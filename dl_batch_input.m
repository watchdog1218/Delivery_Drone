function in = dl_batch_input(mdl, tEnd, demo)
% fast, window-free run of DroneDelivery. demo: struct of ControlPanel Demo* settings, e.g. struct('DemoMode',2,'DemoRun',1)
if nargin < 3, demo = struct(); end
in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('StopTime', num2str(tEnd), 'EnablePacing', 'off');
in = in.setBlockParameter([mdl '/ControlPanel'], 'ShowUI', 'off');
in = in.setBlockParameter([mdl '/Viz3D'], 'ShowUI', 'off');
fn = fieldnames(demo);
for k = 1:numel(fn)
    v = demo.(fn{k}); if isnumeric(v), v = mat2str(v); end
    in = in.setBlockParameter([mdl '/ControlPanel'], fn{k}, v);
end
end
