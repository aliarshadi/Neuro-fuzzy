function q_skew = quaternionSkew(q)

a = -q(1); b = -q(2); c = -q(3);
d =  q(1); e =  q(2); f =  q(3); g =  q(4);

M1 = [g, f, b, a];
M2 = [c, g, d, b];
M3 = [e, a, g, c];
M4 = [d, e, f, g];


q_skew =   [M1; M2; M3; M4]';

end
