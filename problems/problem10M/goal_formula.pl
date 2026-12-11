% goal_formula.pl -- problem10M
%
% Battery levels are read from the guards: "battery > 52" means the patrol
% guard BatteryBelow(52) never broke, "battery < 52" that it did;
% likewise 21 for the go-home guard Inverter(BatteryBelow(21)).
%   ( patrol done with battery > 52: P1 30.0;27.5 and P2 -0.1;-27.6 visited
%   ; battery < 52, sample taken, value over 5, lab 20.0;18.0 visited
%   ; battery < 52 and sample taken )
%   and the cart back at the depot 31.0;-28.7 (within 2 m)
%   and ( battery > 21 and home 9.0;27.0 visited ; battery < 21 ).
goal_formula(S) :-
    (
        (\+ halted_with(guard_break(neg(battery_below(52.0)),_), S),
         visited(point(30.0,27.5), 1.0, S),
         visited(point(-0.1,-27.6), 1.0, S))
        ;
        (halted_with(guard_break(neg(battery_below(52.0)),_), S),
         halted_with(sample_success(_,_,_,soil_patrol,_), S),
         sample_value_over(soil_patrol, 5, S),
         visited(point(20.0,18.0), 1.0, S))
        ;
        (halted_with(guard_break(neg(battery_below(52.0)),_), S),
         halted_with(sample_success(_,_,_,soil_patrol,_), S))
    ),
    tool_position(cart1, CX, CY, S),
    D2 is (CX - 31.0)*(CX - 31.0) + (CY - -28.7)*(CY - -28.7),
    D2 < 4.0,
    (
        (\+ halted_with(guard_break(neg(battery_below(21.0)),_), S),
         visited(point(9.0,27.0), 1.0, S))
        ;
        halted_with(guard_break(neg(battery_below(21.0)),_), S)
    ).
