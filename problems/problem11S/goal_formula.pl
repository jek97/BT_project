% goal_formula.pl -- problem11S
%
% Bug0 start 9.5;-14.0 and goal 9.5;-6.0 reached, both rows ploughed
% (19.1;-6.0 -> -0.1;-6.0 and -0.1;0.0 -> 19.1;0.0), the plow left at home
% 0.0;-13.5 (within 2 m), soil_rows sampled with value 8, the lab 9.5;6.0
% reached, and back home.
goal_formula(S) :-
    visited(point(9.5,-14.0), 1.0, S),
    visited(point(9.5,-6.0), 1.0, S),
    ploughed_between(19.1,-6.0,-0.1,-6.0, S),
    ploughed_between(-0.1,0.0,19.1,0.0, S),
    tool_position(plow1, PX, PY, S),
    D2 is (PX - 0.0)*(PX - 0.0) + (PY - -13.5)*(PY - -13.5),
    D2 < 4.0,
    halted_with(sample_success(_,_,_,soil_rows,_), S),
    sample_value_equal(soil_rows, 8, S),
    visited(point(9.5,6.0), 1.0, S),
    visited(point(0.0,-13.5), 1.0, S).
