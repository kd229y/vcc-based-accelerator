// Pure wiring adapter from the format-v0 CSE memory port to the memories
// exported by the VCC build engine.  Both sides retain one-cycle RAM latency;
// this module adds no registers or arithmetic.
module cse_vcc_adapter
  import ple_cse_pkg::*;
  import cse_vcc_pkg::*;
(
    input  logic [DIR_AW-1:0]       cse_dir_addr,
    output logic [15:0]             cse_dir_data,
    input  logic [SLOT_W-1:0]       cse_cell_addr,
    output logic [127:0]            cse_cell_data,
    input  logic [PT_AW-1:0]        cse_pt_addr,
    output logic [PT_DATA_W-1:0]    cse_pt_data,

    output logic [VCC_CID_AW-1:0]  vcc_cid_addr,
    input  logic [15:0]             vcc_cid_data,
    output logic [VCC_CELL_AW-1:0] vcc_cell_addr,
    input  logic [31:0]             vcc_sc_data,
    input  logic [95:0]             vcc_box_data,
    output logic [VCC_PT_AW-1:0]   vcc_pt_addr,
    input  logic [47:0]             vcc_pt_data
);

  dir_t  dir_word;
  cell_t cell_word;

  // With ENV_G=32 the CSE linear address is {gz[4:0], gy[4:0], gx[4:0]}.
  assign vcc_cid_addr = vcc_morton5(cse_dir_addr[4:0],
                                    cse_dir_addr[9:5],
                                    cse_dir_addr[14:10]);
  assign vcc_cell_addr = cse_cell_addr;
  assign vcc_pt_addr = cse_pt_addr[VCC_PT_AW-1:0];
  assign cse_pt_data = vcc_pt_data;

  always_comb begin
    dir_word = '0;
    if (vcc_cid_data != VCC_EMPTY_CELL) begin
      dir_word.occ = 1'b1;
      dir_word.slot = vcc_cid_data[SLOT_W-1:0];
    end
    cse_dir_data = dir_word;

    cell_word = '0;
    cell_word.hi_z = vcc_box_data[90:80];
    cell_word.hi_y = vcc_box_data[74:64];
    cell_word.hi_x = vcc_box_data[58:48];
    cell_word.lo_z = vcc_box_data[42:32];
    cell_word.lo_y = vcc_box_data[26:16];
    cell_word.lo_x = vcc_box_data[10:0];
    cell_word.count = vcc_sc_data[25:16];
    cell_word.base = vcc_sc_data[15:0];
    cse_cell_data = cell_word;
  end

`ifndef SYNTHESIS
  initial begin
    if (ENV_G != 32 || DIR_AW != 15 || SLOT_W != VCC_CELL_AW || PT_AW < VCC_PT_AW)
      $error("cse_vcc_adapter: incompatible PLE/CSE v2 geometry");
  end
`endif

  logic unused;
  assign unused = cse_pt_addr[PT_AW-1] ^ ^vcc_sc_data[31:26] ^
                  ^{vcc_box_data[95:91], vcc_box_data[79:75], vcc_box_data[63:59],
                    vcc_box_data[47:43], vcc_box_data[31:27], vcc_box_data[15:11]};

endmodule
