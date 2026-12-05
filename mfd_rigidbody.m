function xd = mfd_rigidbody(x, w, mp, m, g, Ixx, Iyy, Izz, zp, kT, kQ, dArm, kGnd, cGnd, cLat, cAng, kDrag)
%#codegen
% 6-DOF rigid body with a package of mass mp hanging zp below the CG. x = [pos(NED); vel(NED); phi theta psi; p q r]
mt = m + mp; Ixe = Ixx + mp*zp^2; Iye = Iyy + mp*zp^2; Ize = Izz;
v = x(4:6);
ph = x(7); th = x(8); p = x(10); q = x(11); r = x(12); ps = x(9);
w2 = w.^2;
T  = kT*sum(w2);
Mx = dArm*kT*(-w2(1) + w2(2) + w2(3) - w2(4));
My = dArm*kT*( w2(1) - w2(2) + w2(3) - w2(4));
Mz = kQ*( w2(1) + w2(2) - w2(3) - w2(4));
cph = cos(ph); sph = sin(ph); cth = cos(th); sth = sin(th); cps = cos(ps); sps = sin(ps);
ax = -(T/mt)*(cph*sth*cps + sph*sps) - kDrag*v(1)/mt;
ay = -(T/mt)*(cph*sth*sps - sph*cps) - kDrag*v(2)/mt;
az = g - (T/mt)*cph*cth - kDrag*v(3)/mt;
if x(3) > 0   % ground contact (z is down): spring-damper + friction
    Fc = max(0, kGnd*x(3) + cGnd*x(6));
    az = az - Fc/mt;
    ax = ax - cLat*x(4)/mt;
    ay = ay - cLat*x(5)/mt;
    Mx = Mx - cAng*p; My = My - cAng*q; Mz = Mz - cAng*r;
end
pd = (Mx - (Ize - Iye)*q*r)/Ixe;
qd = (My - (Ixe - Ize)*p*r)/Iye;
rd = (Mz - (Iye - Ixe)*p*q)/Ize;
phd = p + (q*sph + r*cph)*tan(th);
thd = q*cph - r*sph;
psd = (q*sph + r*cph)/cth;
xd = [v; ax; ay; az; phd; thd; psd; pd; qd; rd];
