function det = mfd_camera(x, pnl, Ts, camFOV, camW, camH, camMinPix, pixNoise, camFps, camLat, pDetect, objs, personAway, noiseOn)
%#codegen
% Down-looking camera model + object recognition. det = [dzSeen; dzRelN; dzRelE; dzConf; perSeen; perRelN; perRelE; perConf]
% rel = object position minus drone position (NED). Frame rate camFps, latency camLat frames.
persistent cnt buf
if isempty(cnt)
    cnt = 0; buf = zeros(8, 8);
end
nCam = max(1, round(1/(camFps*Ts)));
if cnt == 0
    fr = zeros(8, 1);
    h = max(-x(3), 0);
    halfW = h*tan(camFOV*pi/360); halfH = halfW*camH/camW;
    mpp = 2*halfW/camW;                       % meters per pixel on the ground
    c = cos(x(9)); s = sin(x(9));
    for k = 1:2
        if k == 1
            pobj = objs(1, 2:3).'; r = objs(1, 4);
        else
            if pnl(9) > 0.5
                pobj = objs(2, 2:3).';
            else
                pobj = personAway;
            end
            r = objs(2, 4);
        end
        relN = pobj(1) - x(1); relE = pobj(2) - x(2);
        fb =  c*relN + s*relE;                % forward (body)
        rb = -s*relN + c*relE;                % right (body)
        npx = 0;
        if mpp > 0
            npx = 2*r/mpp;                    % apparent size in pixels
        end
        vis = (halfW > 0.05) && (abs(rb) + r <= halfW) && (abs(fb) + r <= halfH);
        if vis && npx >= camMinPix
            hit = 1;
            if noiseOn > 0.5
                hit = double(rand() < pDetect);
            end
            if hit > 0.5
                nf = 0; nr = 0;
                if noiseOn > 0.5
                    nf = pixNoise*mpp*randn(); nr = pixNoise*mpp*randn();
                end
                fb = fb + nf; rb = rb + nr;
                idx = 1 + 4*(k - 1);
                fr(idx) = 1; fr(idx + 1) = c*fb - s*rb; fr(idx + 2) = s*fb + c*rb;
                fr(idx + 3) = min(1, npx/60)*0.97;
            end
        end
    end
    buf = [fr, buf(:, 1:7)];
end
cnt = mod(cnt + 1, nCam);
L = min(max(round(camLat), 0), 7);
det = buf(:, L + 1);
