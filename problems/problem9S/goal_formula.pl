% goal_formula.pl -- problem9S
%
% Survey succeeded with the battery guard never broken (BatteryOver(92) held
% for the whole survey: "battery > 92"), site A 19.1;0.0 reached and sampled,
% and then either the second-site rule was followed (A's value below 5, or
% above 5 and site B 9.5;0.0 reached and sampled) or the robot got back home
% 0.0;-13.5.
goal_formula(S) :-
    \+ halted_with(guard_break(battery_over(92.0),_), S),
    visited(point(19.1,0.0), 1.0, S),
    halted_with(sample_success(_,_,_,sample_a,_), S),
    (
        (
            sample_value_below(sample_a, 5, S)
            ;
            (sample_value_over(sample_a, 5, S),
             visited(point(9.5,0.0), 1.0, S),
             halted_with(sample_success(_,_,_,sample_b,_), S))
        )
        ;
        visited(point(0.0,-13.5), 1.0, S)
    ).
