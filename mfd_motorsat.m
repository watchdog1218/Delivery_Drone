function wc = mfd_motorsat(wcmd, wlim, wMin)
%#codegen
% motor speed limits: idle and the battery-voltage dependent maximum
wc = min(max(wcmd, wMin), wlim);
