function out = dl_run_mission(demo, tEnd)
% Window-free simulation of DroneDelivery with metrics. Example: dl_run_mission(struct('DemoMode',2,'DemoRun',1,'DemoPerson',1,'DemoPersonT0',7,'DemoPersonT1',22), 60)
if nargin < 1 || isempty(demo), demo = struct('DemoMode',2,'DemoRun',1,'DemoFlight',1); end
if nargin < 2, tEnd = 60; end
evalin('base','dl_params');
dz = evalin('base','dzTrue'); wMax = evalin('base','wMax');
out = sim(dl_batch_input('DroneDelivery', tEnd, demo));
[t, X] = gd(out.log_x); [ti, I] = gd(out.log_info); [tw, W] = gd(out.log_w);
Xi = interp1(t, X, ti); Wi = interp1(tw, W, ti);
names = {'IDLE','TAKEOFF','CRUISE','ALIGN','DESCEND','RELEASE','CLIMB','RETURN','LAND','DONE'};
ms = round(I(:,15)); idx = [1; find(diff(ms) ~= 0) + 1];
fprintf('timeline:'); for k = idx.', fprintf('  %.1fs %s', ti(k), names{ms(k)+1}); end, fprintf('\n');
ka = find(I(:,12) < 0.5, 1);
if ~isempty(ka)
    fprintf('release at %.1f s: error to drop-zone center %.2f m, height %.2f m, ground speed %.2f m/s\n', ti(ka), hypot(Xi(ka,1)-dz(1), Xi(ka,2)-dz(2)), -Xi(ka,3), hypot(Xi(ka,4), Xi(ka,5)));
else
    fprintf('package not released\n');
end
air = -Xi(:,3) > 0.3;
fprintf('max roll %.1f deg, max pitch %.1f deg | airborne motor speed %.0f..%.0f rad/s (limit %.0f at nominal voltage)\n', max(abs(Xi(:,7)))*180/pi, max(abs(Xi(:,8)))*180/pi, min(Wi(air,:),[],'all'), max(Wi(air,:),[],'all'), wMax);
fprintf('battery: SOC %.0f%% -> %.0f%%, %.1f V -> %.1f V, mean current in flight %.1f A | final position N %.2f E %.2f (landing error %.2f m), height %.3f m\n', 100*I(1,9), 100*I(end,9), I(1,10), I(end,10), mean(I(air,11)), Xi(end,1), Xi(end,2), hypot(Xi(end,1), Xi(end,2)), -Xi(end,3));
if any(isnan(Xi(:))), fprintf('WARNING: NaN in the state\n'); end
end

function [t, D] = gd(ts)
t = ts.Time(:); D = squeeze(ts.Data); if size(D,1) ~= numel(t), D = D.'; end
end
