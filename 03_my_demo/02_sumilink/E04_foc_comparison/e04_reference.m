function y = e04_reference(x)
% Independent reference: matrix transforms and active-vector dwell times.
phi = [0; 2*pi/3; -2*pi/3];
iab = (2/3) * [cos(phi), sin(phi)]' * reshape(x(1:3),3,1);
c = cos(x(4));
s = sin(x(4));
rotation = [c, s; -s, c];
idq = rotation * iab;
uab = rotation' * reshape(x(5:6),2,1);

vbus = x(7);
duty = ones(3,1) * 0.5;
scale = 0;
valid = vbus > 0;
if valid
    direction = mod(atan2(uab(2), uab(1)), 2*pi);
    sector = min(5, floor(direction/(pi/3)));
    local_angle = direction - sector*(pi/3);
    modulation = sqrt(3)*hypot(uab(1),uab(2))/vbus;
    t1 = modulation*sin(pi/3-local_angle);
    t2 = modulation*sin(local_angle);
    scale = 1/max(1,t1+t2);
    t1 = t1*scale;
    t2 = t2*scale;
    active = [1 1 0 0 0 1; 0 1 1 1 0 0; 0 0 0 1 1 1];
    duty = (1-t1-t2)/2 + active(:,sector+1)*t1 + active(:,mod(sector+1,6)+1)*t2;
end
y = [iab; idq; uab; duty; scale; double(valid)];
end
