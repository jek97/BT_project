% goal_formula.pl -- problem7S
%
% problem2S's goal, with the high-sample branch changed: if the
% sample value is over 5, the row from (0.5,6.0) to (18.5,6.0)
% must be ploughed (ploughed_between checks every cell, ploughing.cell_size,
% on that segment) and the robot must have stopped at the row end.
% The low-sample branch is unchanged from problem2S.
goal_formula(S) :-
    halted_with(sample_success(_,_,_,sample_tree_11,_), S),
    (
        (sample_value_over(sample_tree_11, 5, S),
         ploughed_between(0.5,6.0,18.5,6.0, S),
         visited(point(18.5,6.0), 1.0, S))
        ;
        (sample_value_below(sample_tree_11, 5, S), visited(point(11.3,-15.0), 1.0, S))
    ).
