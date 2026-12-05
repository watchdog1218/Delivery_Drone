function [ref, acmd, tgtOut, rel, stat] = mfd_cmdgen(pnl, det, xh, pay, tk, Ts, mCruiseH, mDropH, mAlignTol, mHold, mSearchTimeout, dzCoarse, homeNE, angleMax)
%#codegen
% Command generator (SIMULATION ONLY). pnl = [flight; mode; LSx; LSy; RSx; RSy; releaseBtn; missionRun; personFlag; stickLayout]
%   mode 0 = VELOCITY (sticks command velocity, position hold), 1 = ANGLE (right stick commands roll/pitch), 2 = AUTO DELIVERY MISSION
%   stickLayout 1: left = up/down + left/right, right = fwd/back + turn.   2 (mode 2): left = up/down + yaw, right = fwd/back + roll
persistent p v tgtPrev tman mState tS aim alignT lostT clearT prevFlight prevMode prevRun
if isempty(p)
    p = zeros(4,1); v = zeros(4,1); tgtPrev = zeros(4,1); tman = zeros(4,1);
    mState = 0; tS = 0; aim = zeros(2,1); alignT = 0; lostT = 0; clearT = 0;
    prevFlight = 0; prevMode = -1; prevRun = 0;
end
vM = 1.0; vZ = 0.6; wY = 1.0472;                 % stick speeds: 1 m/s, 0.6 m/s, 60 deg/s
vlim = [1.5; 1.5; 1.0; 1.5708]; Kf = 2.5; tauA = 0.2;   % reference follower limits and gains
flight = pnl(1) > 0.5; mode = round(pnl(2)); run = pnl(8) > 0.5; sm = round(pnl(10));
climb = pnl(4); fwd = pnl(6);
if sm == 2
    yawS = pnl(3); latS = pnl(5);
else
    latS = pnl(3); yawS = pnl(5);
end
pos = xh(1:2); hAct = -xh(3);
attached = pay(1) > 0.5;
dzSeen = det(1) > 0.5; dzRel = det(2:3);
perSeen = det(5) > 0.5; perRel = det(6:7);
personNear = perSeen && hypot(perRel(1), perRel(2)) < 1.8;
acmd = [0; 0; 0]; rel = 0; alignErr = 0;
% ---- transitions ----
if flight && ~(prevFlight > 0.5)
    tman = [p(1); p(2); 1.0; p(4)]; mState = 0;          % take-off: hover target 1 m
end
if flight && prevFlight > 0.5 && mode ~= prevMode
    tman = [p(1); p(2); max(p(3), 0.3); p(4)]; mState = 0;   % mode switch in flight: hold current reference
end
if ~flight && prevFlight > 0.5
    mState = 0;
end
if mode == 2 && run && ~(prevRun > 0.5) && mState == 9
    mState = 0;                                           % restart after a finished mission
end
if mode == 2 && prevRun > 0.5 && ~run && mState >= 1 && mState <= 6
    mState = 7;                                           % abort: return home and land
end
% ---- target ----
tgt = [p(1); p(2); 0; p(4)];
if ~flight
    tgt = [p(1); p(2); 0; p(4)];                          % land in place
elseif mode == 0
    c = cos(tman(4)); s = sin(tman(4));
    tman(1) = tman(1) + vM*(fwd*c - latS*s)*Ts;
    tman(2) = tman(2) + vM*(fwd*s + latS*c)*Ts;
    tman(3) = min(max(tman(3) + vZ*climb*Ts, 0.3), 3.5);
    tman(4) = tman(4) + wY*yawS*Ts;
    tgt = tman;
elseif mode == 1
    tman(3) = min(max(tman(3) + vZ*climb*Ts, 0.3), 3.5);
    tman(4) = tman(4) + wY*yawS*Ts;
    acmd = [latS*angleMax; -fwd*angleMax; 1];
    tgt = [xh(1); xh(2); tman(3); tman(4)];
else
    tgt = [p(1); p(2); p(3); p(4)];                       % mission idle: hold
    if run || mState >= 7
        if mState == 0
            mState = 1; tS = tk;
        end
        switch mState
            case 1      % TAKEOFF
                tgt = [homeNE(1); homeNE(2); mCruiseH; 0];
                if hAct > mCruiseH - 0.1, mState = 2; end
            case 2      % CRUISE to the coarse drop-zone position
                tgt = [dzCoarse(1); dzCoarse(2); mCruiseH; 0];
                if hypot(pos(1) - dzCoarse(1), pos(2) - dzCoarse(2)) < 0.3
                    mState = 3; tS = tk; aim = dzCoarse; alignT = 0; clearT = 0;
                end
            case 3      % ALIGN over the marker found by the camera (waits while a person is near)
                if dzSeen
                    aim = aim + 0.05*((pos + dzRel) - aim);
                    alignErr = hypot(dzRel(1), dzRel(2));
                    if alignErr < mAlignTol, alignT = alignT + Ts; else, alignT = 0; end
                else
                    alignErr = 9; alignT = 0;
                end
                if personNear, clearT = 0; else, clearT = clearT + Ts; end
                tgt = [aim(1); aim(2); mCruiseH; 0];
                if alignT >= mHold && clearT >= 2.0
                    mState = 4; lostT = 0;
                end
                if tk - tS > mSearchTimeout, mState = 7; end      % marker not found: bring the package back
            case 4      % DESCEND while keeping the marker centered
                if dzSeen
                    aim = aim + 0.05*((pos + dzRel) - aim);
                    alignErr = hypot(dzRel(1), dzRel(2)); lostT = 0;
                else
                    alignErr = 9; lostT = lostT + Ts;
                end
                tgt = [aim(1); aim(2); mDropH; 0];
                if personNear
                    mState = 3; tS = tk; alignT = 0; clearT = 0;
                elseif lostT > 2.0
                    mState = 3; tS = tk; alignT = 0; clearT = 2.0;
                elseif hAct < mDropH + 0.08 && alignErr < 1.5*mAlignTol
                    mState = 5; tS = tk; alignT = 0;
                end
            case 5      % RELEASE the package
                if dzSeen, aim = aim + 0.05*((pos + dzRel) - aim); alignErr = hypot(dzRel(1), dzRel(2)); end
                tgt = [aim(1); aim(2); mDropH; 0]; rel = 1;
                if ~attached
                    alignT = alignT + Ts;
                    if alignT > mHold, mState = 6; end
                end
            case 6      % CLIMB back to cruise height
                tgt = [aim(1); aim(2); mCruiseH; 0];
                if hAct > mCruiseH - 0.1, mState = 7; end
            case 7      % RETURN home
                tgt = [homeNE(1); homeNE(2); mCruiseH; 0];
                if hypot(pos(1) - homeNE(1), pos(2) - homeNE(2)) < 0.3, mState = 8; end
            case 8      % LAND
                tgt = [homeNE(1); homeNE(2); 0; 0];
                if hAct < 0.05, mState = 9; end
            otherwise   % DONE
                tgt = [p(1); p(2); 0; p(4)];
        end
    end
end
if pnl(7) > 0.5, rel = 1; end                             % manual release button
% ---- reference follower (rate-limited, smooth) ----
tv = min(max((tgt - tgtPrev)/Ts, -vlim), vlim);           % target velocity feed-forward
e = tgt - p; e(4) = atan2(sin(e(4)), cos(e(4)));
vdes = min(max(tv + Kf*e, -vlim), vlim);
v = v + (vdes - v)*(Ts/tauA);
p = p + v*Ts;
if flight && mode == 1                                    % ANGLE mode: keep the reference glued to the measured position
    p(1) = xh(1); p(2) = xh(2); v(1) = 0; v(2) = 0; tgt(1) = xh(1); tgt(2) = xh(2);
end
tgtPrev = tgt; prevFlight = double(flight); prevMode = mode; prevRun = double(run);
ref = p; tgtOut = tgt;
stat = [mState; double(personNear); alignErr; double(run)];
