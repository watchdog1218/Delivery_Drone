function [mp, mEst, pay] = mfd_payload(rel, xh, m, payloadMass, relMaxH, relMaxV, noiseOn)
%#codegen
% Package gripper + load cell. pay = [attached; releaseBlocked; mp]. Release only below relMaxH and slower than relMaxV.
persistent attached
if isempty(attached)
    attached = 1;
end
h = max(-xh(3), 0); spd = hypot(xh(4), xh(5));
blocked = 0;
if rel > 0.5 && attached > 0.5
    if h < relMaxH && spd < relMaxV
        attached = 0;
    else
        blocked = 1;
    end
end
mp = payloadMass*attached;
nz = 0;
if noiseOn > 0.5
    nz = 0.005*randn();
end
mEst = m + mp*(1 + nz);                       % load-cell reading for the flight controller
pay = [attached; blocked; mp];
