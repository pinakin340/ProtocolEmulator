// Reusable testbench helpers. Include inside a testbench module.
// Usage:  `include "tb_utils.vh"   then   `CHECK(dout == 8'hA5, "dout after load")

`ifndef TB_UTILS_VH
`define TB_UTILS_VH

// A check passes only when the condition is exactly 1: an X / Z condition (uninitialised flop,
// missing reset, X propagation) FAILS instead of being silently skipped by "if (!X)".
`define CHECK(cond, msg) \
    if ((cond) !== 1'b1) begin $display("FAIL @%0t: %s", $time, msg); errors = errors + 1; end

`define TB_SUMMARY \
    if (errors == 0) $display("PASS: all checks passed"); \
    else             $display("FAIL: %0d check(s) failed", errors);

`endif
