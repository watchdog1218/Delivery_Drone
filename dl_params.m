% dl_params.m - parameters for DroneDelivery (450 mm class, 920 KV, 3S). (EST) = estimate: replace with measured values.
Ts = 0.005;                      % controller sample time [s] (200 Hz)
tEnd = 90;                       % batch simulation stop time [s]
g = 9.81;
% ---- airframe: given specification ----
Ldiag = 0.450; Larm = Ldiag/2; dArm = Larm/sqrt(2);   % diagonal motor distance, CG to motor, X-config moment arm [m]
mFrame = 0.282;                  % frame weight [kg]
mDry = 0.730;                    % vehicle without battery [kg]
mBatt = 0.176;                   % battery [kg]
m = mDry + mBatt;                % empty take-off mass [kg]
mTakeoffMin = 0.800; mTakeoffMax = 1.600;   % allowed take-off weight [kg]
payloadMax = mTakeoffMax - m;    % maximum package mass [kg]
payloadMass = 0.40;              % package used in the mission [kg] (must be <= payloadMax)
if payloadMass > payloadMax, warning('payloadMass exceeds the take-off weight limit'); end
zp = 0.09;                       % (EST) package CG below the vehicle CG [m]
% ---- inertia (EST): motors as point masses + central block + arms as rods ----
mMotor = 0.050;                  % (EST) one motor [kg]
mPlate = 0.45*mFrame; mArms = mFrame - mPlate;        % (EST) frame mass split: center plates / arms
mCtr = (mDry - mFrame - 4*mMotor) + mBatt + mPlate;   % electronics + battery + plates near the center [kg]
Ixx = 4*mMotor*dArm^2 + mCtr/12*(0.11^2 + 0.08^2) + mArms*Larm^2/6;   % [kg m^2]
Iyy = 4*mMotor*dArm^2 + mCtr/12*(0.14^2 + 0.08^2) + mArms*Larm^2/6;
Izz = 8*mMotor*dArm^2 + mCtr/12*(0.14^2 + 0.11^2) + mArms*Larm^2/3;
% ---- propulsion: KV 920, 3S 11.1 V ----
Dprop = 9*0.0254; propPitch = 4.5*0.0254;   % propeller 9 x 4.5 in (given)
KV = 920; Vnom = 11.1;           % motor KV [rpm/V], nominal battery voltage [V]
rhoAir = 1.225; Ct = 0.10;       % (EST) air density, static thrust coefficient
kT = Ct*rhoAir*Dprop^4/(4*pi^2); % (EST) thrust coeff [N/(rad/s)^2]: replace with thrust-stand value
kQ = 0.015*kT;                   % (EST) reaction torque coeff [N m/(rad/s)^2]
tauM = 0.04;                     % (EST) motor+ESC+prop time constant [s]
wMin = 100;                      % idle speed [rad/s]
wMax = 0.78*KV*Vnom*2*pi/60;     % (EST) max speed at nominal voltage under propeller load [rad/s]
tMax = 4*kT*wMax^2;              % max total thrust at nominal voltage [N]
w0 = sqrt(m*g/(4*kT));           % hover speed, empty [rad/s]
w0p = sqrt((m + payloadMass)*g/(4*kT));   % hover speed with package [rad/s]
% ---- ground contact (spring-damper) ----
kGnd = 5000; cGnd = 2*sqrt(kGnd*(m + payloadMass)); cLat = 15; cAng = 0.4;
kDrag = 0.3;                     % (EST) linear air drag [N s/m]: limits the speed in ANGLE mode
% ---- battery (EST capacity chosen to match the 8-10 min flight time) ----
nCell = 3; Cbat = 2.2; Rint = 0.03; SOC0 = 0.90; etaM = 0.65; Pavi = 6;   % cells, capacity [Ah], pack resistance [ohm], initial SOC, motor+ESC efficiency, avionics+camera [W]
% ---- 2.4 GHz radio link ----
rcFreqGHz = 2.4; rcRate = 50; rcDelay = 0.02;   % carrier [GHz], stick update rate [Hz], (EST) latency [s]
% ---- camera (object recognition) and scene objects ----
camFOV = 90; camW = 640; camH = 480;  % (EST) horizontal field of view [deg], image size [px]
camMinPix = 20; pixNoise = 2; camFps = 20; camLat = 2; pDetect = 0.95;   % min marker size [px], pixel noise [px], frame rate [Hz], latency [frames], detection probability
dzTrue = [4.0; 2.0]; dzRadius = 0.30;             % drop-zone marker center (N,E) [m] and radius [m]
personPos = [4.7; 2.6]; personRadius = 0.25; personAway = [-50; -50];   % person (obstacle) when present / absent [m]
objs = [1 dzTrue.' dzRadius; 2 personPos.' personRadius];
dzPosRow = dzTrue.'; personPosRow = personPos.';
% ---- delivery mission ----
homeNE = [0; 0]; dzCoarse = dzTrue + [0.5; -0.4];  % home pad, coarse (GPS-like) drop-zone position with error [m]
mCruiseH = 1.5; mDropH = 0.8; mAlignTol = 0.12; mHold = 1.0; mSearchTimeout = 20;   % heights [m], alignment tolerance [m], hold [s], search timeout [s]
relMaxH = 1.0; relMaxV = 0.5;    % release interlock: max height [m] and ground speed [m/s]
angleMax = 0.52;                 % ANGLE mode: max roll/pitch command [rad] (30 deg)
% ---- sensors (HC-SR04 + IMU) ----
noiseOn = 0;                     % 1: enable sensor / camera noise
nUs = round(0.05/Ts);            % ultrasonic update every 50 ms (20 Hz)
usMin = 0.02; usMax = 4.0; usRes = 0.003;   % HC-SR04 range [m] and resolution [m]
sAtt = 0.002; sRate = 0.005; sVel = 0.02; sPos = 0.01; sUs = 0.003;
% ---- controller gains ----
kpXY = 2.5; kdXY = 3.0; tiltMax = 0.35;
kPhi = 5; kTheta = 5; kPsi = 3; rateMax = 3;
Pz = 6; Iz = 1.5; Dz = 4.5; Nz = 20; aLim = 3;
Prp = 0.085; Irp = 0.150; Drp = 0.0013; Nrp = 60; Mrp = 0.3*4*dArm*kT*(wMax^2 - w0p^2);
Pyw = 0.095; Iyw = 0.070; Dyw = 0; Nyw = 50; Myw = 0.5*4*kQ*(wMax^2 - w0p^2);
x0 = zeros(12,1);                % initial state [pos; vel; euler; rates], on the ground at rest
