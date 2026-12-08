function wc = mfd_mixer(u, kT, kQ, dArm, wMin, wMax)
%#codegen
% u = [T; Mx; My; Mz] -> motor speed commands. Motors: 1 FR(CCW), 2 RL(CCW), 3 FL(CW), 4 RR(CW)
a = u(1)/kT; b = u(2)/(dArm*kT); c = u(3)/(dArm*kT); d = u(4)/kQ;
w2 = 0.25*[a - b + c + d; a + b - c + d; a + b + c - d; a - b - c - d];
w2 = max(w2, wMin^2);
wc = min(sqrt(w2), wMax*1.15);   % real limit is applied by the motor limiter (battery voltage)
