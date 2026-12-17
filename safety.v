// -----------------------------------------------------------------------------
// safety - global safety layer covering both cars
//
// Ports exactly as agreed in elevator_shared_context.md Section 6.
//
// This block is deliberately combinational. The priority order
//     fire > emergency > overload > normal
// is enforced inside elevator_car, as agreed (Section 5 and Section 11): the
// car ignores emergency and overload while fire is high so the recall always
// completes. The safety layer must therefore never gate fire off when an
// emergency is active - it just distributes the flags.
//
// clear_all is held high for as long as fire is high, so any request that
// arrives during a fire is wiped immediately by req_memory.
// out_of_service drives the dispatcher's car availability inputs.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module safety (
    input  wire [1:0] emergency_in,
    input  wire [1:0] overload_in,
    input  wire       fire_in,

    output wire [1:0] emergency,
    output wire [1:0] overload,
    output wire       fire,
    output wire       clear_all,
    output wire [1:0] out_of_service
);

    assign emergency    = emergency_in;
    assign overload     = overload_in;
    assign fire         = fire_in;
    assign clear_all    = fire_in;
    assign out_of_service = emergency_in | overload_in | {2{fire_in}};

endmodule
