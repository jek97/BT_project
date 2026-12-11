% goal_formula.pl -- problem9L
%
% Survey succeeded with the battery guard never broken (BatteryOver(90) held
% for the whole survey: "battery > 90"), site A 46.0;0.0 reached and sampled,
% and then either the second-site rule was followed (A's value below 5, or
% above 5 and site B 32.0;-9.0 reached and sampled) or the robot got back home
% 11.3;-15.0.
goal_formula(S) :-
    \+ halted_with(guard_break(battery_over(90.0),_), S),
    visited(point(46.0,0.0), 1.0, S),
    halted_with(sample_success(_,_,_,sample_a,_), S),
    (
        (
            sample_value_below(sample_a, 5, S)
            ;
            (sample_value_over(sample_a, 5, S),
             visited(point(32.0,-9.0), 1.0, S),
             halted_with(sample_success(_,_,_,sample_b,_), S))
        )
        ;
        visited(point(11.3,-15.0), 1.0, S)
    ).
