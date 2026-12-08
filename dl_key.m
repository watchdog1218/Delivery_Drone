function dl_key(evt, isDown)
% keyboard state shared by the 3D window and the control panel (root appdata)
ks = getappdata(0,'DLKB'); if isempty(ks), ks = zeros(1,4); end
v = double(isDown);
switch evt.Key
    case 'w', ks(2) =  v;   case 's', ks(2) = -v;            % left stick: up / down
    case 'd', ks(1) =  v;   case 'a', ks(1) = -v;            % left stick: right / left
    case 'uparrow', ks(4) =  v;   case 'downarrow', ks(4) = -v;   % right stick: forward / back
    case 'rightarrow', ks(3) =  v;   case 'leftarrow', ks(3) = -v;   % right stick: right / left
    case 'space', ks = zeros(1,4);
    case 'x'
        if isDown, setappdata(0,'DLRel',3); end                  % release package
    case 'c'
        if isDown, setappdata(0,'DLChase', ~isequal(getappdata(0,'DLChase'), true)); end
end
setappdata(0,'DLKB', ks);
end
