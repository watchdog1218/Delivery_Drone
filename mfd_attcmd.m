function rc = mfd_attcmd(att, xh, kPhi, kTheta, kPsi, rateMax)
%#codegen
% attitude P loop -> body rate command
e1 = att(1) - xh(7);
e2 = att(2) - xh(8);
e3 = att(3) - xh(9);
e3 = atan2(sin(e3), cos(e3));
rc = [kPhi*e1; kTheta*e2; kPsi*e3];
rc = min(max(rc, -rateMax), rateMax);
