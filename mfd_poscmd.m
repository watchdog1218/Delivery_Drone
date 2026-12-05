function att = mfd_poscmd(ref, xh, acmd, kpXY, kdXY, g, tiltMax)
%#codegen
% ANGLE mode (acmd(3) = 1): roll/pitch commanded directly. Otherwise position PD -> roll/pitch (rotated by measured yaw)
att = [acmd(1); acmd(2); ref(4)];
if acmd(3) < 0.5
    ax = kpXY*(ref(1) - xh(1)) - kdXY*xh(4);
    ay = kpXY*(ref(2) - xh(2)) - kdXY*xh(5);
    c = cos(xh(9)); s = sin(xh(9));
    thc = -(c*ax + s*ay)/g;
    phc = (-s*ax + c*ay)/g;
    phc = min(max(phc, -tiltMax), tiltMax);
    thc = min(max(thc, -tiltMax), tiltMax);
    att = [phc; thc; ref(4)];
end
