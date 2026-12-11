% goal_formula.pl -- problem10L
%
% Battery levels are read from the guards: "battery > 64" means the patrol
% guard BatteryBelow(64) never broke, "battery < 64" that it did;
% likewise 41 for the go-home guard Inverter(BatteryBelow(41)).
%   ( patrol done with battery > 64: P1 46.0;45.5 and P2 -0.1;45.5 visited
%   ; battery < 64, sample taken, value over 5, lab 32.0;-9.0 visited
%   ; battery < 64 and sample taken )
%   and the cart back at the depot 17.5;-14.5 (within 2 m)
%   and ( battery > 41 and home 11.3;-15.0 visited ; battery < 41 ).
goal_formula(S) :-
    (
        (\+ halted_with(guard_break(neg(battery_below(64.0)),_), S),
         visited(point(46.0,45.5), 1.0, S),
         visited(point(-0.1,45.5), 1.0, S))
        ;
        (halted_with(guard_break(neg(battery_below(64.0)),_), S),
         halted_with(sample_success(_,_,_,soil_patrol,_), S),
         sample_value_over(soil_patrol, 5, S),
         visited(point(32.0,-9.0), 1.0, S))
        ;
        (halted_with(guard_break(neg(battery_below(64.0)),_), S),
         halted_with(sample_success(_,_,_,soil_patrol,_), S))
    ),
    tool_position(cart1, CX, CY, S),
    D2 is (CX - 17.5)*(CX - 17.5) + (CY - -14.5)*(CY - -14.5),
    D2 < 4.0,
    (
        (\+ halted_with(guard_break(neg(battery_below(41.0)),_), S),
         visited(point(11.3,-15.0), 1.0, S))
        ;
        halted_with(guard_break(neg(battery_below(41.0)),_), S)
    ).
