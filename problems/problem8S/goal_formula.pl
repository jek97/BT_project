% goal_formula.pl -- problem8S
%
% The row y=6 (between the tree lines y=3 and y=9) is ploughed and the
% robot stopped at its end (18.5,6.0).
%
% ploughed_between checks the row's INTERIOR (1.5 -> 16.0), not the
% exact p1/p2 of the plowing subtree: DistanceBelow lets the robot
% start/stop up to 1 m from p1/p2, so the endpoint cells may
% legitimately be missed. With cell_size 2.0 one cell spans the whole
% corridor, so lateral noise inside the row still counts.
%
% visited/3 checks the robot stopped within 1.0 m (radius) of the row end.
goal_formula(S) :-
    ploughed_between(1.5,6.0,16.0,6.0, S),
    visited(point(18.5,6.0), 1.0, S).
