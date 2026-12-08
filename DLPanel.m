classdef DLPanel < matlab.System & matlab.system.mixin.Propagates
    % Control panel window (SIMULATION ONLY). Inputs: x(12), info(19).
    % Output pnl(10) = [flight; mode; LSx; LSy; RSx; RSy; releaseBtn; missionRun; personFlag; stickLayout]
    properties (Nontunable)
        SamplePeriod = 0.1;
        ShowUI (1,1) logical = true;
        DemoFlight = 1; DemoMode = 2; DemoRun = 1; DemoLayout = 1;
        DemoPerson = 0; DemoPersonT0 = 0; DemoPersonT1 = 0;
        DemoStick = [0 0 0 0]; DemoStickT0 = 0;
    end
    properties (Access = private)
        Fig; Tsim = 0; Cnt = 0;
    end
    methods (Access = protected)
        function setupImpl(obj, ~, ~)
            obj.Tsim = 0; obj.Cnt = 0;
            if ~obj.ShowUI, return; end
            delete(findall(0,'Type','figure','Tag','DLPanel'));
            setappdata(0,'DLKB',zeros(1,4)); setappdata(0,'DLRel',0);
            f = uifigure('Name','Delivery Drone Control Panel','Tag','DLPanel','Position',[1180 40 470 780], ...
                'KeyPressFcn',@(s,e) dl_key(e,true),'KeyReleaseFcn',@(s,e) dl_key(e,false));
            u.flight = 0; u.run = 0; u.rel = 0; u.drag = 0; u.st = zeros(2,2);
            uilabel(f,'Text','DELIVERY DRONE CONTROL PANEL (simulation only)','Position',[20 745 430 24],'FontWeight','bold','FontSize',14);
            uilabel(f,'Text','Mode','Position',[20 708 80 22]);
            u.dd = uidropdown(f,'Items',{'VELOCITY (sticks = speed, position hold)','ANGLE (right stick = roll / pitch)','AUTO DELIVERY MISSION'},'ItemsData',[0 1 2],'Value',0,'Position',[100 706 350 24]);
            uilabel(f,'Text','Sticks','Position',[20 672 80 22]);
            u.dd2 = uidropdown(f,'Items',{'L: up/down + left/right,  R: fwd/back + turn','Mode 2: L: up/down + yaw,  R: fwd/back + roll'},'ItemsData',[1 2],'Value',1,'Position',[100 670 350 24]);
            uibutton(f,'push','Text','TAKEOFF','Position',[20 626 100 34],'BackgroundColor',[0.6 0.9 0.6],'ButtonPushedFcn',@(s,~) DLPanel.setFlight(s,1));
            uibutton(f,'push','Text','LAND','Position',[128 626 100 34],'BackgroundColor',[1 0.8 0.5],'ButtonPushedFcn',@(s,~) DLPanel.setFlight(s,0));
            uibutton(f,'push','Text','RELEASE','Position',[236 626 100 34],'BackgroundColor',[0.9 0.75 0.5],'ButtonPushedFcn',@(s,~) DLPanel.relPulse(s));
            u.lamp = uilamp(f,'Position',[350 633 20 20],'Color',[0.6 0.6 0.6]);
            u.lampLbl = uilabel(f,'Text','ON GROUND','Position',[376 631 90 22]);
            u.btnRun = uibutton(f,'push','Text','START MISSION','Position',[20 582 208 34],'BackgroundColor',[0.7 0.85 1],'ButtonPushedFcn',@(s,~) DLPanel.toggleRun(s));
            u.chk = uicheckbox(f,'Text','Person near the drop zone','Value',false,'Position',[245 588 220 22]);
            u.ax = gobjects(1,2); u.mk = gobjects(1,2); ttl = {'LEFT STICK','RIGHT STICK'};
            for i = 1:2
                ax = uiaxes(f,'Position',[25 + (i-1)*220 350 200 200]);
                ax.XLim = [-1 1]; ax.YLim = [-1 1]; ax.XTick = []; ax.YTick = []; ax.Box = 'on'; title(ax, ttl{i});
                disableDefaultInteractivity(ax); hold(ax,'on');
                plot(ax,[-1 1],[0 0],'-','Color',[0.7 0.7 0.7],'HitTest','off','PickableParts','none');
                plot(ax,[0 0],[-1 1],'-','Color',[0.7 0.7 0.7],'HitTest','off','PickableParts','none');
                u.mk(i) = plot(ax,0,0,'o','MarkerSize',16,'MarkerFaceColor',[0.2 0.5 0.9],'MarkerEdgeColor','k','HitTest','off','PickableParts','none');
                ax.ButtonDownFcn = @(s,~) DLPanel.dragStart(s,i);
                u.ax(i) = ax;
            end
            f.WindowButtonMotionFcn = @(s,~) DLPanel.dragMove(s);
            f.WindowButtonUpFcn = @(s,~) DLPanel.dragEnd(s);
            uilabel(f,'Text','Drag the sticks with the mouse (they spring back). Keys (click a window first): W/S up/down, A/D left/right, arrows = right stick, Space = center, X = release package, C = chase camera','Position',[20 296 430 48],'WordWrap','on','FontColor',[0.3 0.3 0.3]);
            u.status = uilabel(f,'Text','','Position',[20 20 430 270],'VerticalAlignment','top','FontName','Consolas','WordWrap','on');
            f.UserData = u; obj.Fig = f;
        end
        function y = stepImpl(obj, x, info)
            x = x(:); info = info(:); dt = obj.SamplePeriod; obj.Tsim = obj.Tsim + dt;
            if ~obj.ShowUI || isempty(obj.Fig) || ~isvalid(obj.Fig)
                pf = double(obj.DemoPerson > 0.5 && obj.Tsim >= obj.DemoPersonT0 && obj.Tsim < obj.DemoPersonT1);
                stk = obj.DemoStick*(obj.Tsim >= obj.DemoStickT0);
                y = [double(obj.DemoFlight); obj.DemoMode; stk(1); stk(2); stk(3); stk(4); 0; double(obj.DemoRun); pf; obj.DemoLayout];
                return;
            end
            u = obj.Fig.UserData;
            kb = getappdata(0,'DLKB'); if isempty(kb), kb = zeros(1,4); end
            stk = [u.st(1,:) u.st(2,:)] + kb; stk = max(min(stk,1),-1);
            relK = getappdata(0,'DLRel'); if isempty(relK), relK = 0; end
            relOn = (u.rel > 0) || (relK > 0);
            if u.rel > 0, u.rel = u.rel - 1; obj.Fig.UserData = u; end
            if relK > 0, setappdata(0,'DLRel',relK - 1); end
            obj.Cnt = obj.Cnt + 1;
            if mod(obj.Cnt,4) == 1
                if u.flight > 0.5, set(u.lamp,'Color',[0.1 0.8 0.1]); set(u.lampLbl,'Text','FLYING'); else, set(u.lamp,'Color',[0.6 0.6 0.6]); set(u.lampLbl,'Text','ON GROUND'); end
                names = {'IDLE','TAKEOFF','CRUISE','ALIGN','DESCEND','RELEASE','CLIMB','RETURN','LAND','DONE'};
                ms = round(info(15)); if ms < 0 || ms > 9, ms = 0; end
                blk = ''; if info(13) > 0.5, blk = '  RELEASE BLOCKED (too high or too fast)'; end
                set(u.status,'Text',sprintf(['mission: %s   align error %.2f m\npackage: %.2f kg%s\nbattery: %.0f %%  %.1f V  %.1f A\n' ...
                    'drop zone seen: %d   person seen: %d  near: %d\nN %.2f  E %.2f  h %.2f  yaw %.0f deg'], names{ms+1}, info(17), info(14), blk, 100*info(9), info(10), info(11), ...
                    round(info(1)), round(info(5)), round(info(16)), x(1), x(2), -x(3), x(9)*180/pi));
            end
            drawnow;
            y = [u.flight; u.dd.Value; stk(1); stk(2); stk(3); stk(4); double(relOn); u.run; double(u.chk.Value); u.dd2.Value];
        end
        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type','Discrete', 'SampleTime',obj.SamplePeriod);
        end
        function sz = getOutputSizeImpl(~), sz = [10 1]; end
        function dt = getOutputDataTypeImpl(~), dt = 'double'; end
        function c = isOutputComplexImpl(~), c = false; end
        function f = isOutputFixedSizeImpl(~), f = true; end
    end
    methods (Static, Access = private)
        function u = uget(src), f = ancestor(src,'figure'); u = f.UserData; end
        function uput(src, u), f = ancestor(src,'figure'); f.UserData = u; end
        function setFlight(src, v), u = DLPanel.uget(src); u.flight = v; DLPanel.uput(src, u); end
        function relPulse(src), u = DLPanel.uget(src); u.rel = 3; DLPanel.uput(src, u); end
        function toggleRun(src)
            u = DLPanel.uget(src); u.run = 1 - u.run;
            if u.run > 0.5, u.btnRun.Text = 'ABORT MISSION'; u.btnRun.BackgroundColor = [1 0.6 0.6]; else, u.btnRun.Text = 'START MISSION'; u.btnRun.BackgroundColor = [0.7 0.85 1]; end
            DLPanel.uput(src, u);
        end
        function dragStart(src, which), u = DLPanel.uget(src); u.drag = which; DLPanel.uput(src, u); DLPanel.dragMove(ancestor(src,'figure')); end
        function dragMove(src)
            f = ancestor(src,'figure'); u = f.UserData;
            if ~isfield(u,'drag') || u.drag == 0, return; end
            cp = u.ax(u.drag).CurrentPoint; xy = max(min(cp(1,1:2),1),-1);
            u.st(u.drag,:) = xy; set(u.mk(u.drag),'XData',xy(1),'YData',xy(2)); f.UserData = u;
        end
        function dragEnd(src)
            f = ancestor(src,'figure'); u = f.UserData;
            if u.drag > 0, u.st(u.drag,:) = [0 0]; set(u.mk(u.drag),'XData',0,'YData',0); u.drag = 0; f.UserData = u; end
        end
    end
end
