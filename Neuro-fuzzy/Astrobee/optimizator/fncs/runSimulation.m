% Auxiliary function for simulation
function CONST = runSimulation(CONST, axis, rt, t0, t1, t2)
% Simulates from t0 to t2, switching command at t1 (5 seconds)
% Input: CONST (global structure), axis (control axis), rt (target angle), t0 (initial time), t1 (switch time), t2 (final time)
% Output: Updated CONST with combined simulation results from both segments

% Save initial state
q_0_orig = CONST.State.q_0;
w_0_orig = CONST.State.w_0;
r_T_orig = CONST.State.r_T;
q_T_orig = CONST.State.q_T;

% Part 1: t0 to t1 (no command)
CONST_part1 = CONST; % Copy CONST for part 1
CONST_part1.State.r_T = [0, 0, 0];
r_0 = deg2rad(CONST_part1.State.r_0);
CONST_part1.State.q_T = eul2quat([r_0(3), r_0(2), r_0(1)], 'ZYX');
CONST_part1.Time.Initial = t0;
CONST_part1.Time.Final = t1;
CONST_part1 = fcnDynamicsAstroBee(CONST_part1);

% Part 2: t1 to t2 (with command on specified axis)
CONST_part2 = CONST; % Copy original CONST for part 2
CONST_part2.State.r_T(axis) = rt;
r_T = deg2rad(CONST_part2.State.r_T);
CONST_part2.State.q_T = eul2quat([r_T(3), r_T(2), r_T(1)], 'ZYX');
CONST_part2.State.q_0 = CONST_part1.CurrentState.q_p(end, :);
CONST_part2.State.w_0 = CONST_part1.CurrentState.a_p(end, :);
CONST_part2.Time.Initial = t1;
CONST_part2.Time.Final = t2;
CONST_part2 = fcnDynamicsAstroBee(CONST_part2);

% Combine results into output CONST
CONST.Time.Initial = t0;
CONST.Time.Final = t2;
CONST.Time.Total = [CONST_part1.Time.Total; CONST_part2.Time.Total];

CONST.CurrentState.q_p = [CONST_part1.CurrentState.q_p; CONST_part2.CurrentState.q_p];
CONST.CurrentState.a_p = [CONST_part1.CurrentState.a_p; CONST_part2.CurrentState.a_p];
CONST.CurrentState.c_p = [CONST_part1.CurrentState.c_p; CONST_part2.CurrentState.c_p];
CONST.CurrentState.error = [CONST_part1.CurrentState.error; CONST_part2.CurrentState.error];
CONST.CurrentState.deverror = [CONST_part1.CurrentState.deverror; CONST_part2.CurrentState.deverror];
CONST.CurrentState.T_controlF0 = [CONST_part1.CurrentState.T_controlF0; CONST_part2.CurrentState.T_controlF0];
CONST.CurrentState.q_err = [CONST_part1.CurrentState.q_err; CONST_part2.CurrentState.q_err];

end