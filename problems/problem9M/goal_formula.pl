% goal_formula.pl -- problem9M
%
% Survey succeeded with the battery guard never broken (BatteryOver(85) held
% for the whole survey: "battery > 85"), site A 30.0;0.0 reached and sampled,
% and then either the second-site rule was followed (A's value below 5, or
% above 5 and site B 15.0;-9.0 reached and sampled) or the robot got back home
% 9.0;27.0.
goal_formula(S) :-
    \+ halted_with(guard_break(battery_over(85.0),_), S),
    visited(point(30.0,0.0), 1.0, S),
    halted_with(sample_success(_,_,_,sample_a,_), S),
    (
        (
            sample_value_below(sample_a, 5, S)
            ;
            (sample_value_over(sample_a, 5, S),
             visited(point(15.0,-9.0), 1.0, S),
             halted_with(sample_success(_,_,_,sample_b,_), S))
        )
        ;
        visited(point(9.0,27.0), 1.0, S)
    ).
