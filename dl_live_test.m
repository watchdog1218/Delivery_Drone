function dl_live_test()
% integration test: drives the control panel UI through a scripted delivery mission while DroneDelivery runs in real time
mdl = 'DroneDelivery'; evalin('base','dl_params');
setappdata(0,'DL_flags',zeros(1,4));
set_param(mdl,'StopTime','34');
tm = timer('ExecutionMode','fixedSpacing','Period',0.5,'TimerFcn',@(~,~) tick(mdl));
c = onCleanup(@() cleanup(tm, mdl));
start(tm);
out = sim(mdl);
stop(tm);
[ti, I] = gd(out.log_info); [t, X] = gd(out.log_x);
names = {'IDLE','TAKEOFF','CRUISE','ALIGN','DESCEND','RELEASE','CLIMB','RETURN','LAND','DONE'};
ms = round(I(:,15)); idx = [1; find(diff(ms) ~= 0) + 1];
fprintf('timeline:'); for k = idx.', fprintf('  %.1fs %s', ti(k), names{ms(k)+1}); end, fprintf('\n');
ka = find(I(:,12) < 0.5, 1); Xi = interp1(t, X, ti);
if ~isempty(ka), dz = evalin('base','dzTrue'); fprintf('release at %.1f s, error to drop zone %.2f m\n', ti(ka), hypot(Xi(ka,1)-dz(1), Xi(ka,2)-dz(2))); else, fprintf('no release\n'); end
end

function tick(mdl)
try, t = get_param(mdl,'SimulationTime'); catch, return; end
fl = getappdata(0,'DL_flags');
f = findall(0,'Type','figure','Tag','DLPanel'); if isempty(f), return; end
u = f.UserData;
if t >= 1 && fl(1) == 0
    u.dd.Value = 2; u.flight = 1; u.run = 1; f.UserData = u; fl(1) = 1; disp('[test] t>=1: MISSION mode, TAKEOFF, START MISSION');
elseif t >= 7 && fl(2) == 0
    u.chk.Value = true; fl(2) = 1; disp('[test] t>=7: person enters the drop zone');
elseif t >= 13 && fl(3) == 0
    u.chk.Value = false; fl(3) = 1; disp('[test] t>=13: person leaves');
end
setappdata(0,'DL_flags',fl);
end

function cleanup(tm, mdl)
try, stop(tm); delete(tm); catch, end
try, set_param(mdl,'StopTime','inf'); catch, end
end

function [t, D] = gd(ts)
t = ts.Time(:); D = squeeze(ts.Data); if size(D,1) ~= numel(t), D = D.'; end
end
