function fis = fisChangeValues(fis, X)

% === INPUT 1: ERROR ===
% Variables del MOPSO: X(1) a X(6)
% Para que los trapecios estén bien formados, el optimizador debe garantizar:
% 0 < X(1) <= X(2) <= X(3) <= X(4) <= X(5) <= X(6)

% MF4 (Z): Centrada en 0, cae a 0 en X(2) y -X(2), empieza a caer en X(1) y -X(1)
fis.Inputs(1).MembershipFunctions(4).Parameters = [-X(2) -X(1) X(1) X(2)];

% MF5 (PS): Sube desde X(1), hace meseta entre X(2) y X(3), cae en X(4)
fis.Inputs(1).MembershipFunctions(5).Parameters = [X(1) X(2) X(3) X(4)];
% Simétrica MF3 (NS)
fis.Inputs(1).MembershipFunctions(3).Parameters = [-X(4) -X(3) -X(2) -X(1)];

% MF6 (P): Sube desde X(3), hace meseta entre X(4) y X(5), cae en X(6)
fis.Inputs(1).MembershipFunctions(6).Parameters = [X(3) X(4) X(5) X(6)];
% Simétrica MF2 (N)
fis.Inputs(1).MembershipFunctions(2).Parameters = [-X(6) -X(5) -X(4) -X(3)];

% MF7 (PB): Sube desde X(5), satura en X(6) hacia adelante
fis.Inputs(1).MembershipFunctions(7).Parameters = [X(5) X(6) 9998 9999];
% Simétrica MF1 (NB)
fis.Inputs(1).MembershipFunctions(1).Parameters = [-9999 -9998 -X(6) -X(5)];


% === INPUT 2: DERIVADA DEL ERROR ===
% Variables del MOPSO: X(7) a X(12)
% Condición: 0 < X(7) <= X(8) <= X(9) <= X(10) <= X(11) <= X(12)

% MF4 (Z):
fis.Inputs(2).MembershipFunctions(4).Parameters = [-X(8) -X(7) X(7) X(8)];

% MF5 (PS) y MF3 (NS):
fis.Inputs(2).MembershipFunctions(5).Parameters = [X(7) X(8) X(9) X(10)];
fis.Inputs(2).MembershipFunctions(3).Parameters = [-X(10) -X(9) -X(8) -X(7)];

% MF6 (P) y MF2 (N):
fis.Inputs(2).MembershipFunctions(6).Parameters = [X(9) X(10) X(11) X(12)];
fis.Inputs(2).MembershipFunctions(2).Parameters = [-X(12) -X(11) -X(10) -X(9)];

% MF7 (PB) y MF1 (NB):
fis.Inputs(2).MembershipFunctions(7).Parameters = [X(11) X(12) 9998 9999];
fis.Inputs(2).MembershipFunctions(1).Parameters = [-9999 -9998 -X(12) -X(11)];

end