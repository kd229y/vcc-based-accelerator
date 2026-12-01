// Wiring and format conversion for two independent native VCC read ports.
// Address at an edge produces data in the following cycle.
module cse_vcc_adapter
  import ple_cse_pkg::*;
  import cse_vcc_pkg::*;
(
    input  logic [1:0][DIR_AW-1:0]       cse_dir_addr,
    output logic [1:0][15:0]             cse_dir_data,
    input  logic [1:0][SLOT_W-1:0]       cse_cell_addr,
    output logic [1:0][127:0]            cse_cell_data,
    input  logic [1:0][PT_AW-1:0]        cse_pt_addr,
    output logic [1:0][PT_DATA_W-1:0]    cse_pt_data,
    output logic [1:0][VCC_CID_AW-1:0]   vcc_cid_addr,
    input  logic [1:0][15:0]             vcc_cid_data,
    output logic [1:0][VCC_CELL_AW-1:0]  vcc_cell_addr,
    input  logic [1:0][31:0]             vcc_sc_data,
    input  logic [1:0][95:0]             vcc_box_data,
    output logic [1:0][VCC_PT_AW-1:0]    vcc_pt_addr,
    input  logic [1:0][47:0]             vcc_pt_data
);
  for (genvar i = 0; i < 2; ++i) begin : g_port
    dir_t dir_word;
    cell_t cell_word;
    assign vcc_cid_addr[i] = vcc_morton5(cse_dir_addr[i][4:0],
                                          cse_dir_addr[i][9:5],
                                          cse_dir_addr[i][14:10]);
    assign vcc_cell_addr[i] = cse_cell_addr[i];
    assign vcc_pt_addr[i] = cse_pt_addr[i][VCC_PT_AW-1:0];
    assign cse_pt_data[i] = vcc_pt_data[i];

    always_comb begin
      dir_word = '0;
      if (vcc_cid_data[i] != VCC_EMPTY_CELL) begin
        dir_word.occ = 1'b1;
        dir_word.slot = vcc_cid_data[i][SLOT_W-1:0];
      end
      cse_dir_data[i] = dir_word;

      cell_word = '0;
      cell_word.hi_z = vcc_box_data[i][90:80];
      cell_word.hi_y = vcc_box_data[i][74:64];
      cell_word.hi_x = vcc_box_data[i][58:48];
      cell_word.lo_z = vcc_box_data[i][42:32];
      cell_word.lo_y = vcc_box_data[i][26:16];
      cell_word.lo_x = vcc_box_data[i][10:0];
      cell_word.count = vcc_sc_data[i][25:16];
      cell_word.base = vcc_sc_data[i][15:0];
      cse_cell_data[i] = cell_word;
    end

    logic unused;
    assign unused = cse_pt_addr[i][PT_AW-1] ^ ^vcc_sc_data[i][31:26] ^
                    ^{vcc_box_data[i][95:91], vcc_box_data[i][79:75], vcc_box_data[i][63:59],
                      vcc_box_data[i][47:43], vcc_box_data[i][31:27], vcc_box_data[i][15:11]};
  end

  if (ENV_G != 32 || DIR_AW != 15 || SLOT_W != VCC_CELL_AW || PT_AW < VCC_PT_AW) begin : g_bad_geometry
    initial $error("cse_vcc_adapter: incompatible PLE/CSE v2 geometry");
  end
endmodule
