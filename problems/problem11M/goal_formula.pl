% goal_formula.pl -- problem11M
%
% Bug0 start 20.0;-18.0 and goal 20.0;-9.0 reached, both rows ploughed
% (30.0;-9.0 -> -0.1;-9.0 and -0.1;0.0 -> 30.0;0.0), the plow left at home
% 9.0;27.0 (within 2 m), soil_rows sampled with value 8, the lab 20.0;9.0
% reached, and back home.
goal_formula(S) :-
    visited(point(20.0,-18.0), 1.0, S),
    visited(point(20.0,-9.0), 1.0, S),
    ploughed_between(30.0,-9.0,-0.1,-9.0, S),
    ploughed_between(-0.1,0.0,30.0,0.0, S),
    tool_position(plow1, PX, PY, S),
    D2 is (PX - 9.0)*(PX - 9.0) + (PY - 27.0)*(PY - 27.0),
    D2 < 4.0,
    halted_with(sample_success(_,_,_,soil_rows,_), S),
    sample_value_equal(soil_rows, 8, S),
    visited(point(20.0,9.0), 1.0, S),
    visited(point(9.0,27.0), 1.0, S).
