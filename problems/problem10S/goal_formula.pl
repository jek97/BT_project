% goal_formula.pl -- problem10S
%
% Battery levels are read from the guards: "battery > 65" means the patrol
% guard BatteryBelow(65) never broke, "battery < 65" that it did;
% likewise 42 for the go-home guard Inverter(BatteryBelow(42)).
%   ( patrol done with battery > 65: P1 19.1;-14.0 and P2 -0.1;14.0 visited
%   ; battery < 65, sample taken, value over 5, lab 9.5;6.0 visited
%   ; battery < 65 and sample taken )
%   and the cart back at the depot 20.0;15.0 (within 2 m)
%   and ( battery > 42 and home 0.0;-13.5 visited ; battery < 42 ).
goal_formula(S) :-
    (
        (\+ halted_with(guard_break(neg(battery_below(65.0)),_), S),
         visited(point(19.1,-14.0), 1.0, S),
         visited(point(-0.1,14.0), 1.0, S))
        ;
        (halted_with(guard_break(neg(battery_below(65.0)),_), S),
         halted_with(sample_success(_,_,_,soil_patrol,_), S),
         sample_value_over(soil_patrol, 5, S),
         visited(point(9.5,6.0), 1.0, S))
        ;
        (halted_with(guard_break(neg(battery_below(65.0)),_), S),
         halted_with(sample_success(_,_,_,soil_patrol,_), S))
    ),
    tool_position(cart1, CX, CY, S),
    D2 is (CX - 20.0)*(CX - 20.0) + (CY - 15.0)*(CY - 15.0),
    D2 < 4.0,
    (
        (\+ halted_with(guard_break(neg(battery_below(42.0)),_), S),
         visited(point(0.0,-13.5), 1.0, S))
        ;
        halted_with(guard_break(neg(battery_below(42.0)),_), S)
    ).
