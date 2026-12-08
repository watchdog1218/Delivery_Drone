function out = mfd_rclink(pnl, tk, Ts, rcRate, rcDelay)
%#codegen
% 2.4 GHz radio link: sticks, switches and buttons are sampled at rcRate and delayed by rcDelay (tk keeps the block at Ts)
persistent cnt hold buf
if isempty(cnt)
    cnt = 0; hold = pnl; buf = repmat(pnl, 1, 20);
end
nS = max(1, round(1/(rcRate*Ts)));
nD = min(max(round(rcDelay/Ts), 0), 19);
if cnt == 0
    hold = pnl;
end
cnt = mod(cnt + 1, nS);
buf = [hold, buf(:, 1:19)];
d = buf(:, nD + 1);
out = pnl;
idx = [1 2 3 4 5 6 7 10];                    % transmitter-side signals; mission start (8) and scene flag (9) bypass the radio
out(idx) = d(idx) + 0*tk;
