classdef DLViz3D < matlab.System
    % Live 3D view of the delivery drone (SIMULATION ONLY). Inputs: x(12), w(4), ref(4), tgt(4), info(19).
    properties (Nontunable)
        SamplePeriod = 0.2;
        ShowUI (1,1) logical = true;
        ArmLength = 0.159; HoverSpeed = 566; MaxSpeed = 834; DroneScale = 2; PropRadius = 0.1143;
        DzPos = [4 2]; DzRadius = 0.3; PersonPos = [4.7 2.6]; CamFOV = 90; CamRatio = 0.75; CBat = 2.2;
    end
    properties (Access = private)
        Fig; Ax; HG; HP; HC; HS; HD; HT; HR; HTg; Bars; Hud; HPay; HFall; HCam; HDz; HPer; HPerson;
        Ang = zeros(1,4); Tsim = 0; Trail = nan(3,600); WasChase = false; Cnt = 0; PrevAtt = 1; TRel = -1; PosRel = [0 0 0];
    end
    methods (Access = protected)
        function setupImpl(obj, ~, ~, ~, ~, ~)
            obj.Ang = zeros(1,4); obj.Tsim = 0; obj.Trail = nan(3,600); obj.WasChase = false; obj.Cnt = 0; obj.PrevAtt = 1; obj.TRel = -1;
            if ~obj.ShowUI, return; end
            delete(findall(0,'Type','figure','Tag','DLViz3D'));
            setappdata(0,'DLKB',zeros(1,4)); setappdata(0,'DLChase',false); setappdata(0,'DLRel',0);
            fig = figure('Name','Delivery drone 3D flight (live)','NumberTitle','off','Color','w','Tag','DLViz3D', ...
                'Position',[40 60 1120 720],'KeyPressFcn',@(s,e) dl_key(e,true),'KeyReleaseFcn',@(s,e) dl_key(e,false));
            ax = axes('Parent',fig,'Position',[0.03 0.05 0.66 0.90]); hold(ax,'on');
            axis(ax,[-2 6.5 -2 6.5 0 3.5]); daspect(ax,[1 1 1]); grid(ax,'on'); box(ax,'on');
            xlabel(ax,'East [m]'); ylabel(ax,'North [m]'); zlabel(ax,'Up [m]'); view(ax,-38,24);
            [gx, gy] = meshgrid(-2:0.5:6.5); [I, J] = ndgrid(1:size(gx,1), 1:size(gx,2));
            surf(ax, gx, gy, zeros(size(gx)), mod(I+J,2), 'EdgeColor','none','FaceColor','flat');
            colormap(ax, [0.88 0.92 0.88; 0.80 0.86 0.80]);
            th = linspace(0, 2*pi, 40);
            plot3(ax, 0.3*cos(th), 0.3*sin(th), 0.004*ones(size(th)), 'Color',[0.9 0.6 0],'LineWidth',2); text(ax, 0, -0.5, 0.02, 'HOME','FontWeight','bold','Color',[0.9 0.5 0]);
            dz = obj.DzPos; rz = obj.DzRadius;
            patch(dz(2)+rz*cos(th), dz(1)+rz*sin(th), 0.005*ones(size(th)), [0.2 0.45 0.9], 'Parent',ax, 'EdgeColor','none');
            plot3(ax, dz(2)+[-rz rz]*0.7, dz(1)+[-rz rz]*0.7, [0.007 0.007], 'w-', 'LineWidth',3); plot3(ax, dz(2)+[-rz rz]*0.7, dz(1)+[rz -rz]*0.7, [0.007 0.007], 'w-', 'LineWidth',3);
            text(ax, dz(2), dz(1)-0.55, 0.02, 'DROP ZONE','FontWeight','bold','Color',[0.1 0.3 0.8],'HorizontalAlignment','center');
            obj.HDz = plot3(ax, dz(2)+(rz+0.1)*cos(th), dz(1)+(rz+0.1)*sin(th), 0.01*ones(size(th)), '-', 'Color',[0.1 0.8 0.1], 'LineWidth',3, 'Visible','off');
            pp = obj.PersonPos; hp0 = hgtransform('Parent',ax); hp0.Matrix = makehgtform('translate',[pp(2) pp(1) 0]);
            [cx, cy, cz] = cylinder(0.2, 16); surf(ax, cx, cy, 1.45*cz, 'Parent',hp0, 'FaceColor',[0.85 0.3 0.2], 'EdgeColor','none');
            [sx, sy, sz] = sphere(10); surf(ax, 0.11*sx, 0.11*sy, 1.58 + 0.11*sz, 'Parent',hp0, 'FaceColor',[0.95 0.8 0.65], 'EdgeColor','none');
            set(hp0,'Visible','off'); obj.HPerson = hp0;
            obj.HPer = plot3(ax, pp(2)+0.4*cos(th), pp(1)+0.4*sin(th), 0.01*ones(size(th)), '-', 'Color',[0.9 0.1 0.1], 'LineWidth',3, 'Visible','off');
            obj.HCam = plot3(ax, NaN, NaN, NaN, '-', 'Color',[1 0.55 0], 'LineWidth',1);
            d = obj.ArmLength; hg = hgtransform('Parent',ax); mp = d*[1 1; -1 -1; 1 -1; -1 1];
            colArm = {[0.85 0.10 0.10], [0.95 0.95 0.95], [0.85 0.10 0.10], [0.95 0.95 0.95]};
            rP = obj.PropRadius; hp = gobjects(1,4);
            for k = 1:4
                plot3(ax, [0 mp(k,1)], [0 mp(k,2)], [0 0], 'Parent',hg, 'LineWidth',6, 'Color',colArm{k});
                [cx, cy, cz] = cylinder(0.014, 16);
                surf(ax, cx+mp(k,1), cy+mp(k,2), -0.03*cz, 'Parent',hg, 'FaceColor',[0.1 0.1 0.1], 'EdgeColor','none');
                hp(k) = hgtransform('Parent',hg);
                patch(rP*cos(th), rP*sin(th), zeros(size(th)), [0.3 0.5 0.9], 'Parent',hp(k), 'FaceAlpha',0.15, 'EdgeColor','none');
                plot3(ax, [-rP rP], [0 0], [0 0], 'Parent',hp(k), 'Color',[0.1 0.1 0.1], 'LineWidth',3);
            end
            DLViz3D.cuboid(hg, [0 0 -0.012], [0.12 0.12 0.02], [0.15 0.15 0.15]);
            DLViz3D.cuboid(hg, [0 0 -0.04], [0.06 0.06 0.03], [0.25 0.25 0.25]);
            DLViz3D.cuboid(hg, [0 0 0.03], [0.10 0.035 0.03], [0.25 0.25 0.35]);
            DLViz3D.cuboid(hg, [0.07 0 0.035], [0.03 0.03 0.03], [0.05 0.05 0.05]);
            patch([0.10 0.05 0.05], [0 0.03 -0.03], [-0.052 -0.052 -0.052], [1 0.85 0], 'Parent',hg, 'EdgeColor','none');
            hpay = hgtransform('Parent',hg); DLViz3D.cuboid(hpay, [0 0 0.115], [0.12 0.10 0.08], [0.75 0.55 0.25]);
            plot3(ax, [-0.05 -0.05], [0 0], [0.06 0.075], 'Parent',hpay, 'Color','k', 'LineWidth',2); plot3(ax, [0.05 0.05], [0 0], [0.06 0.075], 'Parent',hpay, 'Color','k', 'LineWidth',2);
            hc = hgtransform('Parent',hg);
            [cx, cy, cz] = cylinder([0 1], 20);
            surf(ax, cx, cy, cz, 'Parent',hc, 'FaceColor',[1 0.55 0], 'FaceAlpha',0.18, 'EdgeColor','none');
            hf = hgtransform('Parent',ax); DLViz3D.cuboid(hf, [0 0 0], [0.12 0.10 0.08], [0.75 0.55 0.25]); set(hf,'Visible','off');
            obj.HS = patch(0.14*cos(th), 0.14*sin(th), 0.003*ones(size(th)), 'k', 'Parent',ax, 'FaceAlpha',0.25, 'EdgeColor','none');
            obj.HD = plot3(ax, [0 0], [0 0], [0 0], ':', 'Color',[0.4 0.4 0.4]);
            obj.HT = plot3(ax, NaN, NaN, NaN, '-', 'Color',[0.1 0.4 0.9], 'LineWidth',1.6);
            obj.HR = plot3(ax, NaN, NaN, NaN, 'x', 'Color',[0.9 0.1 0.1], 'MarkerSize',10, 'LineWidth',2);
            obj.HTg = plot3(ax, NaN, NaN, NaN, 'd', 'MarkerFaceColor',[0.2 0.8 0.2], 'MarkerEdgeColor','k', 'MarkerSize',9);
            light(ax, 'Position',[2 -2 4], 'Style','infinite'); lighting(ax,'gouraud');
            ab = axes('Parent',fig,'Position',[0.76 0.70 0.21 0.22]);
            obj.Bars = bar(ab, 1:4, zeros(1,4)); ylim(ab,[0 1.2*obj.MaxSpeed]); grid(ab,'on'); title(ab,'Motor speed [rad/s]');
            xticklabels(ab,{'M1','M2','M3','M4'});
            obj.Hud = uicontrol(fig,'Style','text','Units','normalized','Position',[0.72 0.12 0.27 0.54],'HorizontalAlignment','left','FontName','Consolas','FontSize',10,'BackgroundColor','w');
            uicontrol(fig,'Style','text','Units','normalized','Position',[0.72 0.01 0.27 0.10],'HorizontalAlignment','left','FontSize',9,'BackgroundColor','w','ForegroundColor',[0.3 0.3 0.3], ...
                'String','Click this window, then: W/S up/down, A/D left/right, arrow keys = right stick, Space = center, X = release, C = chase cam.');
            obj.Fig = fig; obj.Ax = ax; obj.HG = hg; obj.HP = hp; obj.HC = hc; obj.HPay = hpay; obj.HFall = hf;
        end
        function stepImpl(obj, x, w, ref, tgt, info)
            if ~obj.ShowUI || isempty(obj.Fig) || ~isgraphics(obj.Fig), return; end
            x = x(:); w = w(:); ref = ref(:); tgt = tgt(:); info = info(:);
            dt = obj.SamplePeriod; obj.Tsim = obj.Tsim + dt; vis = obj.DroneScale; obj.Cnt = obj.Cnt + 1;
            C = [0 1 0; 1 0 0; 0 0 -1]; dirs = [-1 -1 1 1];
            ph = x(7); tha = x(8); ps = x(9);
            Rb = DLViz3D.eul2rot(ph, tha, ps); pd = C*x(1:3);
            set(obj.HG, 'Matrix', [vis*C*Rb, pd; 0 0 0 1]);
            obj.Ang = obj.Ang + dirs.*(w.'/obj.HoverSpeed)*4*pi*dt;
            mp = obj.ArmLength*[1 1; -1 -1; 1 -1; -1 1];
            for j = 1:4
                set(obj.HP(j), 'Matrix', makehgtform('translate',[mp(j,:) -0.035])*makehgtform('zrotate',obj.Ang(j)));
            end
            h = max(-x(3), 0); dr = min(max(h/max(cos(ph)*cos(tha),0.2), 0.02), 4); rr = dr*tan(deg2rad(7.5));
            set(obj.HC, 'Matrix', makehgtform('translate',[0.07 0 0.05])*makehgtform('scale',[rr rr dr]/vis));
            th = linspace(0, 2*pi, 40);
            set(obj.HS, 'XData', pd(1)+0.14*vis*cos(th), 'YData', pd(2)+0.14*vis*sin(th));
            set(obj.HD, 'XData', [pd(1) pd(1)], 'YData', [pd(2) pd(2)], 'ZData', [0 pd(3)]);
            obj.Trail = [obj.Trail(:,2:end), pd];
            if mod(obj.Cnt,3) == 1, set(obj.HT, 'XData', obj.Trail(1,:), 'YData', obj.Trail(2,:), 'ZData', obj.Trail(3,:)); end
            set(obj.HR, 'XData', ref(2), 'YData', ref(1), 'ZData', ref(3));
            set(obj.HTg, 'XData', tgt(2), 'YData', tgt(1), 'ZData', tgt(3));
            if mod(obj.Cnt,3) == 1, obj.Bars.YData = w.'; end
            % package: hanging under the drone, then falling to the ground after release
            att = info(12) > 0.5;
            if att, set(obj.HPay,'Visible','on'); else, set(obj.HPay,'Visible','off'); end
            if obj.PrevAtt > 0.5 && ~att, obj.TRel = obj.Tsim; obj.PosRel = [pd(1) pd(2) pd(3) - 0.115*vis]; end
            obj.PrevAtt = double(att);
            if ~att && obj.TRel >= 0
                tf = obj.Tsim - obj.TRel; z = max(obj.PosRel(3) - 4.905*tf^2, 0.04*vis);
                set(obj.HFall, 'Matrix', makehgtform('translate',[obj.PosRel(1) obj.PosRel(2) z])*makehgtform('scale',vis), 'Visible','on');
            else
                set(obj.HFall, 'Visible','off');
            end
            % object recognition overlays and camera footprint
            if info(1) > 0.5, set(obj.HDz,'Visible','on'); else, set(obj.HDz,'Visible','off'); end
            if info(19) > 0.5, set(obj.HPerson,'Visible','on'); else, set(obj.HPerson,'Visible','off'); end
            if info(5) > 0.5, set(obj.HPer,'Visible','on'); else, set(obj.HPer,'Visible','off'); end
            if h > 0.05
                hw = h*tan(obj.CamFOV*pi/360); hh = hw*obj.CamRatio; c = cos(ps); s = sin(ps);
                fb = [hh hh -hh -hh]; rb = [hw -hw -hw hw];
                PN = x(1) + c*fb - s*rb; PE = x(2) + s*fb + c*rb;
                ex = [PE PE(1) NaN pd(1) PE(1) NaN pd(1) PE(2) NaN pd(1) PE(3) NaN pd(1) PE(4)];
                ey = [PN PN(1) NaN pd(2) PN(1) NaN pd(2) PN(2) NaN pd(2) PN(3) NaN pd(2) PN(4)];
                ez = [0.01*ones(1,5) NaN pd(3) 0.01 NaN pd(3) 0.01 NaN pd(3) 0.01 NaN pd(3) 0.01];
                set(obj.HCam, 'XData', ex, 'YData', ey, 'ZData', ez);
            else
                set(obj.HCam, 'XData', NaN, 'YData', NaN, 'ZData', NaN);
            end
            if mod(obj.Cnt,3) == 1
                names = {'IDLE','TAKEOFF','CRUISE','ALIGN','DESCEND','RELEASE','CLIMB','RETURN','LAND','DONE'};
                ms = round(info(15)); if ms < 0 || ms > 9, ms = 0; end
                tRem = (info(9) - 0.2)*obj.CBat*3600/max(info(11), 0.1)/60;
                blk = ''; if info(13) > 0.5, blk = '  RELEASE BLOCKED'; end
                set(obj.Hud, 'String', sprintf(['t     = %6.1f s\nmission: %s\nalign err %.2f m\n\nN %.2f  E %.2f  h %.2f\nroll %.1f  pitch %.1f  yaw %.0f deg\n\nbattery %.0f %%  %.1f V  %.1f A\nremaining %.1f min\npackage %.2f kg%s\n\ndrop zone seen %d  (conf %.2f)\nperson seen %d  near %d'], ...
                    obj.Tsim, names{ms+1}, info(17), x(1), x(2), h, ph*180/pi, tha*180/pi, ps*180/pi, 100*info(9), info(10), info(11), max(tRem,0), info(14), blk, round(info(1)), info(4), round(info(5)), round(info(16))));
            end
            chase = isequal(getappdata(0,'DLChase'), true);
            if chase
                cp = pd + C*(DLViz3D.eul2rot(0,0,ps)*[-1.6; 0; -0.8]);
                set(obj.Ax, 'CameraPosition', cp.', 'CameraTarget', pd.', 'CameraUpVector',[0 0 1], 'CameraViewAngle',40);
            elseif obj.WasChase
                view(obj.Ax, -38, 24); camva(obj.Ax, 'auto');
            end
            obj.WasChase = chase;
            drawnow;
        end
        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type','Discrete', 'SampleTime',obj.SamplePeriod);
        end
    end
    methods (Static, Access = private)
        function Rb = eul2rot(ph, th, ps)
            Rx = [1 0 0; 0 cos(ph) -sin(ph); 0 sin(ph) cos(ph)];
            Ry = [cos(th) 0 sin(th); 0 1 0; -sin(th) 0 cos(th)];
            Rz = [cos(ps) -sin(ps) 0; sin(ps) cos(ps) 0; 0 0 1];
            Rb = Rz*Ry*Rx;
        end
        function cuboid(parent, c, s, col)
            [X, Y, Z] = ndgrid([-1 1]);
            V = [X(:) Y(:) Z(:)].*(s/2) + c;
            F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
            patch('Vertices',V,'Faces',F,'FaceColor',col,'EdgeColor','none','Parent',parent);
        end
    end
end
