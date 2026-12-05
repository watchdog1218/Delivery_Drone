function xh = mfd_sensor(x, noiseOn, nUs, sAtt, sRate, sVel, sPos, sUs, usMin, usMax, usRes)
%#codegen
% IMU (attitude, rates) + HC-SR04 (slant range along body z, 20 Hz, quantized) + ideal XY/velocity source
persistent cnt dHold
if isempty(cnt)
    cnt = 0;
    dHold = usMin;
end
att  = x(7:9)   + noiseOn*sAtt*randn(3,1);
rate = x(10:12) + noiseOn*sRate*randn(3,1);
vel  = x(4:6)   + noiseOn*sVel*randn(3,1);
pos  = x(1:3)   + noiseOn*sPos*randn(3,1);
if cnt == 0
    h  = max(-x(3), 0);
    cp = cos(x(7))*cos(x(8));
    d  = h/max(cp, 0.2) + noiseOn*sUs*randn(1,1);
    d  = min(max(d, usMin), usMax);
    dHold = round(d/usRes)*usRes;
end
cnt = mod(cnt + 1, nUs);
hEst = dHold*cos(att(1))*cos(att(2));   % tilt-compensated height
pos(3) = -hEst;
xh = [pos; vel; att; rate];
