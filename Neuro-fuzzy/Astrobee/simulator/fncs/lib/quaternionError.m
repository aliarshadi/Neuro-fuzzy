function q_error = quaternionError(q, q_T)

% q_skew = quaternionSkew(q_T)';
% 
% q_error = q_skew*q';

q_Tskew =  [ q_T(4),  q_T(3), -q_T(2), q_T(1);
            -q_T(3),  q_T(4),  q_T(1), q_T(2);
             q_T(2), -q_T(1),  q_T(4), q_T(3);
            -q_T(1), -q_T(2), -q_T(3), q_T(4)];

qinv = [-q(1), -q(2), -q(3), q(4)];

q_error = q_Tskew*qinv';


end



