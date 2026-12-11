function F = empuje(u, p)
% Empuje identificado F(u) [N] (parabola hasta 255); por encima de 255 se extiende con la pendiente en 255
% (solo para simular el actuador sin saturacion). La helice no empuja hacia atras: F >= 0.
c = p.Fcuad;
ua = min(u, 255);
F = polyval(c, ua) + (2*c(1)*255 + c(2)) * max(u - 255, 0);
F = max(F, 0);
end
