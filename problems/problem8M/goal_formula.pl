% goal_formula.pl -- problem8M
%
% The row y=-18.0 is ploughed and the robot stopped at its end (0.5,-18.0).
% Same reasoning as problem8S's goal_formula.pl: interior of the row
% only (28.0 -> 2.0) because DistanceBelow allows 1 m slack at p1/p2.
%
% visited/3: the robot stopped within 1.0 m (radius) of the row end.
goal_formula(S) :-
    ploughed_between(28.0,-18.0,2.0,-18.0, S),
    visited(point(0.5,-18.0), 1.0, S).
