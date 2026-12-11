% goal_formula.pl -- problem11L
%
% Bug0 start 22.2;-14.5 and goal 0.5;0.0 reached, both rows ploughed
% (-0.1;27.0 -> 46.0;27.0 and 46.0;36.0 -> -0.1;36.0), the plow left at home
% 11.3;-15.0 (within 2 m), soil_rows sampled with value 8, the lab 32.0;-18.0
% reached, and back home.
goal_formula(S) :-
    visited(point(22.2,-14.5), 1.0, S),
    visited(point(0.5,0.0), 1.0, S),
    ploughed_between(-0.1,27.0,46.0,27.0, S),
    ploughed_between(46.0,36.0,-0.1,36.0, S),
    tool_position(plow1, PX, PY, S),
    D2 is (PX - 11.3)*(PX - 11.3) + (PY - -15.0)*(PY - -15.0),
    D2 < 4.0,
    halted_with(sample_success(_,_,_,soil_rows,_), S),
    sample_value_equal(soil_rows, 8, S),
    visited(point(32.0,-18.0), 1.0, S),
    visited(point(11.3,-15.0), 1.0, S).
