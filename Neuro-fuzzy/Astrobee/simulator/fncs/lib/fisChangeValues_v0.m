function fis = fisChangeValues_v0(fis, X)

% FIS configuration with actual parameters
fis.Inputs(1).MembershipFunctions(1).Parameters = [-9999 -9998 -X(3) -X(3)];
fis.Inputs(1).MembershipFunctions(2).Parameters = [-X(3) -X(3) -X(2) -X(2)];
fis.Inputs(1).MembershipFunctions(3).Parameters = [-X(2) -X(2) -X(1) -1e-9];
fis.Inputs(1).MembershipFunctions(4).Parameters = [-X(1) -1e-9  1e-9  X(1)];
fis.Inputs(1).MembershipFunctions(5).Parameters = [ 1e-9  X(1)  X(2)  X(2)];
fis.Inputs(1).MembershipFunctions(6).Parameters = [ X(2)  X(2)  X(3)  X(3)];
fis.Inputs(1).MembershipFunctions(7).Parameters = [ X(3)  X(3)  9998  9999];

% Adjust membership functions for Input 2 (angular velocity error)
fis.Inputs(2).MembershipFunctions(1).Parameters = [-9999 -9998 -X(6) -X(6)];
fis.Inputs(2).MembershipFunctions(2).Parameters = [-X(6) -X(6) -X(5) -X(5)];
fis.Inputs(2).MembershipFunctions(3).Parameters = [-X(5) -X(5) -X(4) -1e-9];
fis.Inputs(2).MembershipFunctions(4).Parameters = [-X(4) -1e-9  1e-9  X(4)];
fis.Inputs(2).MembershipFunctions(5).Parameters = [ 1e-9  X(4)  X(5)  X(5)];
fis.Inputs(2).MembershipFunctions(6).Parameters = [ X(5)  X(5)  X(6)  X(6)];
fis.Inputs(2).MembershipFunctions(7).Parameters = [ X(6)  X(6)  9998  9999];
end