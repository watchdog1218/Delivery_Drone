function T = mfd_thrust(a, ref, xh, mEst, g, tMax)
%#codegen
% vertical acceleration command -> total thrust with tilt compensation, using the load-cell mass estimate mEst
cp = max(cos(xh(7))*cos(xh(8)), 0.5);
T = mEst*(g + a)/cp;
T = min(max(T, 0), 1.2*tMax);
if ref(3) < 0.02 && xh(3) > -0.05
    T = 0;
end
