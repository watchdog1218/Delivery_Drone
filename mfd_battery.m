function [bat, wlim] = mfd_battery(w, Ts, nCell, Cbat, Rint, SOC0, etaM, Pavi, kQ, wMax, Vnom)
%#codegen
% Battery: open-circuit voltage from SOC, current from electrical power, sag through Rint. bat = [SOC; V; I]
persistent soc
if isempty(soc)
    soc = SOC0;
end
Pmech = kQ*sum(w.^3);                         % motor torque kQ*w^2 times speed
Pel = Pmech/etaM + Pavi;
voc = nCell*(3.3 + 0.9*soc);
disc = max(voc^2 - 4*Rint*Pel, 0);
I = (voc - sqrt(disc))/(2*Rint);
V = voc - I*Rint;
soc = max(soc - I*Ts/(3600*Cbat), 0);
bat = [soc; V; I];
wlim = wMax*V/Vnom;                           % motor speed limit follows the battery voltage
