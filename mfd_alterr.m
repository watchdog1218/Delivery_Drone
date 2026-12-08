function eh = mfd_alterr(ref, xh)
%#codegen
eh = ref(3) + xh(3);   % height error [m]; xh(3) is z (down)
