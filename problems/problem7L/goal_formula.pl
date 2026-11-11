% goal_formula.pl -- problem7L
%
% problem2L's goal, with the high-sample branch changed: if the
% sample value is over 5, the row from (45.5,-36.0) to (0.5,-36.0)
% must be ploughed (ploughed_between checks every cell, ploughing.cell_size,
% on that segment) and the robot must have stopped at the row end.
% The low-sample branch is unchanged from problem2L.
goal_formula(S) :-
    halted_with(sample_success(_,_,_,sample_tree_11,_), S),
    (
        (sample_value_over(sample_tree_11, 5, S),
         ploughed_between(45.5,-36.0,0.5,-36.0, S),
         visited(point(0.5,-36.0), 1.0, S))
        ;
        (sample_value_below(sample_tree_11, 5, S), visited(point(11.3,-15.0), 1.0, S))
    ).
