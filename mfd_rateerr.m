function [ep, eq, er] = mfd_rateerr(rc, xh)
%#codegen
ep = rc(1) - xh(10);
eq = rc(2) - xh(11);
er = rc(3) - xh(12);
