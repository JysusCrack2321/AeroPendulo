function u = inv_empuje(F, p)
% Inversa de empuje.m: duty que da el empuje F; por debajo de la zona muerta sigue la pendiente (u < 0 pide menos)
c = p.Fcuad;
udz = (-c(2) + sqrt(c(2)^2 - 4*c(1)*c(3))) / (2*c(1));
F255 = polyval(c, 255);
if F <= 0
    u = udz + F / (2*c(1)*udz + c(2));
elseif F > F255
    u = 255 + (F - F255) / (2*c(1)*255 + c(2));
else
    u = (-c(2) + sqrt(c(2)^2 - 4*c(1)*(c(3) - F))) / (2*c(1));
end
end
