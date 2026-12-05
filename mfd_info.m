function info = mfd_info(det, bat, pay, stat, pnl)
%#codegen
% status vector for the 3D view and the panel: det(8), bat(3), pay(3), stat(4), person flag(1)
info = [det(:); bat(:); pay(:); stat(:); pnl(9)];
