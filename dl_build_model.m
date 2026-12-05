function dl_build_model()
% Builds DroneDelivery.slx: deployable flight controller + simulation-only blocks (panel, radio, plant, battery, camera, payload, 3D view)
evalin('base','dl_params');
mdl = 'DroneDelivery';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); open_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','ode4','FixedStep','0.001','StopTime','inf','EnableMultiTasking','off','AutoInsertRateTranBlk','on','EnablePacing','on','PacingRate','1');
P = @(b,p) set_param([mdl '/' b],'Position',p);
% ---- command layer (SIM ONLY) ----
add_block('simulink/Sources/Clock',[mdl '/Clock']);
add_block('simulink/Discrete/Zero-Order Hold',[mdl '/ZOH_t'],'SampleTime','Ts');
add_block('simulink/User-Defined Functions/MATLAB System',[mdl '/ControlPanel'],'System','DLPanel');
mkMF(mdl,'RCLink','mfd_rclink.m',{'Ts','rcRate','rcDelay'});
mkMF(mdl,'CmdGen','mfd_cmdgen.m',{'Ts','mCruiseH','mDropH','mAlignTol','mHold','mSearchTimeout','dzCoarse','homeNE','angleMax'});
add_block('simulink/Signal Routing/Goto',[mdl '/Goto_ref'],'GotoTag','ref','TagVisibility','global');
add_block('simulink/Signal Routing/Goto',[mdl '/Goto_acmd'],'GotoTag','acmd','TagVisibility','global');
% ---- deployable flight controller ----
add_block('simulink/Signal Routing/From',[mdl '/From_ref'],'GotoTag','ref');
add_block('simulink/Signal Routing/From',[mdl '/From_xh'],'GotoTag','xh');
add_block('simulink/Signal Routing/From',[mdl '/From_acmd'],'GotoTag','acmd');
add_block('simulink/Signal Routing/From',[mdl '/From_mest'],'GotoTag','mest');
add_block('built-in/SubSystem',[mdl '/FlightController']);
build_controller([mdl '/FlightController']);
add_block('simulink/Signal Routing/Goto',[mdl '/Goto_wcmd'],'GotoTag','wcmd','TagVisibility','global');
% ---- plant, battery, sensors (SIM ONLY) ----
add_block('simulink/Signal Routing/From',[mdl '/From_wcmd'],'GotoTag','wcmd');
add_block('built-in/SubSystem',[mdl '/Quadrotor']);
build_plant([mdl '/Quadrotor']);
add_block('simulink/Discrete/Zero-Order Hold',[mdl '/ZOH_x'],'SampleTime','Ts');
add_block('simulink/Discrete/Zero-Order Hold',[mdl '/ZOH_w'],'SampleTime','Ts');
mkMF(mdl,'Sensors','mfd_sensor.m',{'noiseOn','nUs','sAtt','sRate','sVel','sPos','sUs','usMin','usMax','usRes'});
add_block('simulink/Signal Routing/Goto',[mdl '/Goto_xh'],'GotoTag','xh','TagVisibility','global');
mkMF(mdl,'Battery','mfd_battery.m',{'Ts','nCell','Cbat','Rint','SOC0','etaM','Pavi','kQ','wMax','Vnom'});
% ---- delivery: package gripper + load cell ----
mkMF(mdl,'Payload','mfd_payload.m',{'m','payloadMass','relMaxH','relMaxV','noiseOn'});
add_block('simulink/Signal Routing/Goto',[mdl '/Goto_mest'],'GotoTag','mest','TagVisibility','global');
add_block('simulink/Discrete/Unit Delay',[mdl '/UD_pay'],'SampleTime','Ts','InitialCondition','[1;0;payloadMass]');
% ---- object recognition: camera + detector ----
mkMF(mdl,'Camera','mfd_camera.m',{'Ts','camFOV','camW','camH','camMinPix','pixNoise','camFps','camLat','pDetect','objs','personAway','noiseOn'});
mkMF(mdl,'Info','mfd_info.m',{});
add_block('simulink/Discrete/Unit Delay',[mdl '/UD_info'],'SampleTime','0.1','InitialCondition','zeros(19,1)');
% ---- 3D view and logging (SIM ONLY) ----
add_block('simulink/User-Defined Functions/MATLAB System',[mdl '/Viz3D'],'System','DLViz3D');
set_param([mdl '/Viz3D'],'ArmLength','dArm','HoverSpeed','w0p','MaxSpeed','wMax','DzPos','dzPosRow','DzRadius','dzRadius','PersonPos','personPosRow','CamFOV','camFOV','CamRatio','camH/camW','CBat','Cbat','PropRadius','Dprop/2');
logs = {'log_x','log_w','log_ref','log_xh','log_info'}; dec = {'5','5','1','1','1'};
for k = 1:numel(logs)
    add_block('simulink/Sinks/To Workspace',[mdl '/' logs{k}],'VariableName',logs{k},'SaveFormat','Timeseries','Decimation',dec{k});
end
% ---- HIL interface placeholder (HIL ONLY, commented out in simulation mode) ----
hil = [mdl '/HIL_IO'];
add_block('built-in/SubSystem',hil);
add_block('simulink/Signal Routing/From',[hil '/From_wcmd'],'GotoTag','wcmd');
add_block('simulink/Sinks/Terminator',[hil '/Term_wcmd']);
cst = {'xh_hw','zeros(12,1)','xh'; 'ref_hw','[0;0;1;0]','ref'; 'acmd_hw','[0;0;0]','acmd'; 'mest_hw','m','mest'};
for k = 1:size(cst,1)
    add_block('simulink/Sources/Constant',[hil '/' cst{k,1}],'Value',cst{k,2},'SampleTime','Ts');
    add_block('simulink/Signal Routing/Goto',[hil '/Goto_' cst{k,3}],'GotoTag',cst{k,3},'TagVisibility','global');
    ln(hil,[cst{k,1} '/1'],['Goto_' cst{k,3} '/1']);
end
ln(hil,'From_wcmd/1','Term_wcmd/1');
Simulink.BlockDiagram.arrangeSystem(hil);
% ---- connections ----
ln(mdl,'Clock/1','ZOH_t/1'); ln(mdl,'ControlPanel/1','RCLink/1'); ln(mdl,'ZOH_t/1','RCLink/2'); ln(mdl,'RCLink/1','CmdGen/1');
ln(mdl,'Camera/1','CmdGen/2'); ln(mdl,'Sensors/1','CmdGen/3'); ln(mdl,'UD_pay/1','CmdGen/4'); ln(mdl,'ZOH_t/1','CmdGen/5');
ln(mdl,'CmdGen/1','Goto_ref/1'); ln(mdl,'CmdGen/2','Goto_acmd/1');
ln(mdl,'CmdGen/4','Payload/1'); ln(mdl,'Sensors/1','Payload/2');
ln(mdl,'Payload/1','Quadrotor/2'); ln(mdl,'Payload/2','Goto_mest/1'); ln(mdl,'Payload/3','UD_pay/1'); ln(mdl,'Payload/3','Info/3');
ln(mdl,'From_ref/1','FlightController/1'); ln(mdl,'From_xh/1','FlightController/2'); ln(mdl,'From_acmd/1','FlightController/3'); ln(mdl,'From_mest/1','FlightController/4');
ln(mdl,'FlightController/1','Goto_wcmd/1');
ln(mdl,'From_wcmd/1','Quadrotor/1'); ln(mdl,'Quadrotor/1','ZOH_x/1'); ln(mdl,'ZOH_x/1','Sensors/1'); ln(mdl,'Sensors/1','Goto_xh/1');
ln(mdl,'ZOH_x/1','Camera/1'); ln(mdl,'ControlPanel/1','Camera/2');
ln(mdl,'Quadrotor/2','ZOH_w/1'); ln(mdl,'ZOH_w/1','Battery/1'); ln(mdl,'Battery/2','Quadrotor/3'); ln(mdl,'Battery/1','Info/2');
ln(mdl,'Camera/1','Info/1'); ln(mdl,'CmdGen/5','Info/4'); ln(mdl,'ControlPanel/1','Info/5');
ln(mdl,'Info/1','UD_info/1'); ln(mdl,'UD_info/1','ControlPanel/2'); ln(mdl,'Quadrotor/1','ControlPanel/1');
ln(mdl,'Quadrotor/1','Viz3D/1'); ln(mdl,'Quadrotor/2','Viz3D/2'); ln(mdl,'CmdGen/1','Viz3D/3'); ln(mdl,'CmdGen/3','Viz3D/4'); ln(mdl,'Info/1','Viz3D/5');
ln(mdl,'Quadrotor/1','log_x/1'); ln(mdl,'Quadrotor/2','log_w/1'); ln(mdl,'CmdGen/1','log_ref/1'); ln(mdl,'Sensors/1','log_xh/1'); ln(mdl,'Info/1','log_info/1');
% ---- layout ----
P('Clock',[30 60 60 80]); P('ZOH_t',[90 60 130 80]); P('ControlPanel',[190 40 330 140]); P('RCLink',[390 50 490 110]); P('CmdGen',[560 30 720 170]); P('Goto_ref',[790 40 850 60]); P('Goto_acmd',[790 80 850 100]);
P('From_ref',[30 235 90 255]); P('From_xh',[30 270 90 290]); P('From_acmd',[30 305 90 325]); P('From_mest',[30 340 90 360]); P('FlightController',[160 230 330 370]); P('Goto_wcmd',[400 290 470 310]);
P('From_wcmd',[30 455 100 475]); P('Quadrotor',[160 430 330 560]); P('ZOH_x',[400 440 450 460]); P('Sensors',[500 430 640 500]); P('Goto_xh',[700 455 760 475]); P('ZOH_w',[400 520 450 540]); P('Battery',[500 520 640 600]);
P('Payload',[160 640 330 740]); P('Goto_mest',[400 650 470 670]); P('UD_pay',[400 700 450 720]); P('Camera',[500 640 640 740]); P('Info',[700 640 820 740]); P('UD_info',[870 660 920 680]);
P('Viz3D',[160 800 330 900]); P('log_x',[400 800 480 820]); P('log_w',[400 840 480 860]); P('log_ref',[520 800 600 820]); P('log_xh',[520 840 600 860]); P('log_info',[640 800 720 820]);
P('HIL_IO',[30 960 270 1040]);
% ---- tags: everything simulation-related can be commented out at once with dl_hil_mode('hil') ----
set_param([mdl '/ControlPanel'],'SimulateUsing','Interpreted execution'); set_param([mdl '/Viz3D'],'SimulateUsing','Interpreted execution');
simB = {'Clock','ZOH_t','ControlPanel','RCLink','CmdGen','Goto_ref','Goto_acmd','Payload','Goto_mest','UD_pay','Camera','Battery','ZOH_w','Info','UD_info','Quadrotor','From_wcmd','ZOH_x','Sensors','Goto_xh','Viz3D','log_x','log_w','log_ref','log_xh','log_info'};
for k = 1:numel(simB), set_param([mdl '/' simB{k}],'Tag','SIM_ONLY','AttributesFormatString','SIM ONLY'); end
depB = {'From_ref','From_xh','From_acmd','From_mest','FlightController','Goto_wcmd'};
for k = 1:numel(depB), set_param([mdl '/' depB{k}],'Tag','DEPLOY','AttributesFormatString','DEPLOYABLE'); end
set_param(hil,'Tag','HIL_ONLY','AttributesFormatString','HIL ONLY (replace with real I/O)');
colors = {'FlightController','lightBlue'; 'Quadrotor','orange'; 'Sensors','green'; 'CmdGen','yellow'; 'ControlPanel','yellow'; 'RCLink','yellow'; 'Viz3D','cyan'; 'Camera','magenta'; 'Payload','orange'; 'Battery','red'};
for k = 1:size(colors,1), set_param([mdl '/' colors{k,1}],'BackgroundColor',colors{k,2}); end
set_param(hil,'BackgroundColor','gray');
subs = {[mdl '/FlightController'], [mdl '/FlightController/AltCtrl'], [mdl '/FlightController/RateCtrl'], [mdl '/Quadrotor']};
for k = 1:numel(subs), Simulink.BlockDiagram.arrangeSystem(subs{k}); end
% ---- on-canvas notes and one-click HIL switches ----
a = Simulink.Annotation(mdl,'COMMAND LAYER (simulation only): control panel -> 2.4 GHz radio link -> command generator'); a.Position = [30 10];
a = Simulink.Annotation(mdl,'FLIGHT CONTROLLER (deployable core)'); a.Position = [30 200];
a = Simulink.Annotation(mdl,'PLANT / BATTERY / SENSORS (simulation only)'); a.Position = [30 395];
a = Simulink.Annotation(mdl,'DELIVERY (package gripper) and OBJECT RECOGNITION (camera) (simulation only)'); a.Position = [30 605];
a = Simulink.Annotation(mdl,'3D VIEW / LOGGING (simulation only)'); a.Position = [30 770];
a = Simulink.Annotation(mdl,'HIL INTERFACE placeholder (commented out in simulation mode)'); a.Position = [30 925];
try
    a = Simulink.Annotation(mdl,'>>> HIL MODE: click here to comment out ALL simulation blocks <<<'); a.Position = [300 960]; a.ClickFcn = 'dl_hil_mode(''hil'')'; a.FontSize = 12;
    a = Simulink.Annotation(mdl,'>>> SIM MODE: click here to restore simulation blocks <<<'); a.Position = [300 990]; a.ClickFcn = 'dl_hil_mode(''sim'')'; a.FontSize = 12;
catch
end
set_param(mdl,'InitFcn','mdlDir = fileparts(get_param(''DroneDelivery'',''FileName'')); if ~isempty(mdlDir), addpath(mdlDir); end; dl_params;');
save_system(mdl, fullfile(pwd,[mdl '.slx']));
end

function build_controller(fc)
add_block('simulink/Sources/In1',[fc '/ref']);
add_block('simulink/Sources/In1',[fc '/xh']);
add_block('simulink/Sources/In1',[fc '/acmd']);
add_block('simulink/Sources/In1',[fc '/mest']);
add_block('simulink/Sinks/Out1',[fc '/wcmd']);
mkMF(fc,'PosCtrl','mfd_poscmd.m',{'kpXY','kdXY','g','tiltMax'});
mkMF(fc,'AttCtrl','mfd_attcmd.m',{'kPhi','kTheta','kPsi','rateMax'});
mkMF(fc,'Mixer','mfd_mixer.m',{'kT','kQ','dArm','wMin','wMax'});
add_block('simulink/Signal Routing/Mux',[fc '/uMux'],'Inputs','2');
% altitude loop
ac = [fc '/AltCtrl'];
add_block('built-in/SubSystem',ac);
add_block('simulink/Sources/In1',[ac '/ref']);
add_block('simulink/Sources/In1',[ac '/xh']);
add_block('simulink/Sources/In1',[ac '/mest']);
add_block('simulink/Sinks/Out1',[ac '/T']);
mkMF(ac,'AltErr','mfd_alterr.m',{});
addPID([ac '/PID_alt'],'Pz','Iz','Dz','Nz','aLim');
mkMF(ac,'Thrust','mfd_thrust.m',{'g','tMax'});
ln(ac,'ref/1','AltErr/1'); ln(ac,'xh/1','AltErr/2'); ln(ac,'AltErr/1','PID_alt/1');
ln(ac,'PID_alt/1','Thrust/1'); ln(ac,'ref/1','Thrust/2'); ln(ac,'xh/1','Thrust/3'); ln(ac,'mest/1','Thrust/4'); ln(ac,'Thrust/1','T/1');
% body-rate loop
rc = [fc '/RateCtrl'];
add_block('built-in/SubSystem',rc);
add_block('simulink/Sources/In1',[rc '/rc']);
add_block('simulink/Sources/In1',[rc '/xh']);
add_block('simulink/Sinks/Out1',[rc '/M']);
mkMF(rc,'RateErr','mfd_rateerr.m',{});
addPID([rc '/PID_p'],'Prp','Irp','Drp','Nrp','Mrp');
addPID([rc '/PID_q'],'Prp','Irp','Drp','Nrp','Mrp');
addPID([rc '/PID_r'],'Pyw','Iyw','Dyw','Nyw','Myw');
add_block('simulink/Signal Routing/Mux',[rc '/Mx'],'Inputs','3');
ln(rc,'rc/1','RateErr/1'); ln(rc,'xh/1','RateErr/2');
ln(rc,'RateErr/1','PID_p/1'); ln(rc,'RateErr/2','PID_q/1'); ln(rc,'RateErr/3','PID_r/1');
ln(rc,'PID_p/1','Mx/1'); ln(rc,'PID_q/1','Mx/2'); ln(rc,'PID_r/1','Mx/3'); ln(rc,'Mx/1','M/1');
% cascade
ln(fc,'ref/1','PosCtrl/1'); ln(fc,'xh/1','PosCtrl/2'); ln(fc,'acmd/1','PosCtrl/3'); ln(fc,'PosCtrl/1','AttCtrl/1'); ln(fc,'xh/1','AttCtrl/2');
ln(fc,'ref/1','AltCtrl/1'); ln(fc,'xh/1','AltCtrl/2'); ln(fc,'mest/1','AltCtrl/3'); ln(fc,'AttCtrl/1','RateCtrl/1'); ln(fc,'xh/1','RateCtrl/2');
ln(fc,'AltCtrl/1','uMux/1'); ln(fc,'RateCtrl/1','uMux/2'); ln(fc,'uMux/1','Mixer/1'); ln(fc,'Mixer/1','wcmd/1');
end

function build_plant(qd)
add_block('simulink/Sources/In1',[qd '/wcmd']);
add_block('simulink/Sources/In1',[qd '/mp']);
add_block('simulink/Sources/In1',[qd '/wlim']);
add_block('simulink/Sinks/Out1',[qd '/x']);
add_block('simulink/Sinks/Out1',[qd '/w']);
mkMF(qd,'MotorSat','mfd_motorsat.m',{'wMin'});
add_block('simulink/Math Operations/Sum',[qd '/Sum'],'Inputs','+-');
add_block('simulink/Math Operations/Gain',[qd '/invTau'],'Gain','1/tauM');
add_block('simulink/Continuous/Integrator',[qd '/MotorInt'],'InitialCondition','wMin*ones(4,1)');
mkMF(qd,'RigidBody6DOF','mfd_rigidbody.m',{'m','g','Ixx','Iyy','Izz','zp','kT','kQ','dArm','kGnd','cGnd','cLat','cAng','kDrag'});
add_block('simulink/Continuous/Integrator',[qd '/StateInt'],'InitialCondition','x0');
ln(qd,'wcmd/1','MotorSat/1'); ln(qd,'wlim/1','MotorSat/2'); ln(qd,'MotorSat/1','Sum/1'); ln(qd,'MotorInt/1','Sum/2');
ln(qd,'Sum/1','invTau/1'); ln(qd,'invTau/1','MotorInt/1');
ln(qd,'StateInt/1','RigidBody6DOF/1'); ln(qd,'MotorInt/1','RigidBody6DOF/2'); ln(qd,'mp/1','RigidBody6DOF/3');
ln(qd,'RigidBody6DOF/1','StateInt/1'); ln(qd,'StateInt/1','x/1'); ln(qd,'MotorInt/1','w/1');
end

function addPID(blk,P,I,D,N,lim)
add_block('simulink/Continuous/PID Controller', blk);
set_param(blk,'TimeDomain','Discrete-time');
set_param(blk,'SampleTime','Ts','P',P,'I',I,'D',D,'N',N);
set_param(blk,'LimitOutput','on','UpperSaturationLimit',lim,'LowerSaturationLimit',['-' lim],'AntiWindupMode','clamping');
end

function mkMF(sys,name,file,pars)
blk = [sys '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk);
ch = sfroot().find('-isa','Stateflow.EMChart','Path',blk);
ch.Script = fileread(file);
for k = 1:numel(pars)
    dd = ch.find('-isa','Stateflow.Data','Name',pars{k});
    dd.Scope = 'Parameter';
end
end

function ln(sys,a,b)
add_line(sys,a,b,'autorouting','smart');
end
