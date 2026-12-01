// Native memory layout exported by vcc-based-accelerator/build_engine.
// PLE v2 already uses the same -2 m Q14 origin, so no coordinate arithmetic is
// required at this boundary.
/* verilator lint_off UNUSEDPARAM */
package cse_vcc_pkg;

  localparam int VCC_CID_AW  = 15;
  localparam int VCC_CELL_AW = 12;
  // Match the VCC Nexys A7-100T profile: 16K hash slots, at most 12,288 points.
  // CID still addresses all 32K coarse cells independently of point capacity.
  localparam int VCC_PT_AW   = 14;
  localparam logic [15:0] VCC_EMPTY_CELL = 16'hffff;

  function automatic logic [VCC_CID_AW-1:0] vcc_morton5(
      input logic [4:0] x,
      input logic [4:0] y,
      input logic [4:0] z
  );
    for (int i = 0; i < 5; ++i) begin
      vcc_morton5[3*i]   = x[i];
      vcc_morton5[3*i+1] = y[i];
      vcc_morton5[3*i+2] = z[i];
    end
  endfunction

endpackage
/* verilator lint_on UNUSEDPARAM */
