"""Specialize the generated two-bank builder for the ASIC overlay only."""


def prepare_filter(work):
    def edit(filename, changes):
        path = work / filename
        text = path.read_text()
        for old, new in changes:
            if text.count(old) != 1:
                raise ValueError(f"Unexpected {filename} interface: {old}")
            text = text.replace(old, new)
        path.write_text(text)

    # Retained points are submitted one at a time, with age stable through
    # allocation. Fresh points always have age zero. The slot follows exactly
    # the same 5 scatter registers as its selected coordinates.
    edit("filter_bank_v0.v", [
        ("input  wire               start,", """input wire [1:0]          insert_age,
  output wire [1:0]         read_age,
  input  wire               start,"""),
        ("  ram_sdp_split #(.DW(49)", """  ram_sdp_split #(.DW(2), .AW(HASH_AW), .DEPTH(C)) u_age (
    .clk(clk), .we(h_we), .waddr(h_waddr), .wdata(insert_age),
    .raddr(h_raddr), .rdata(read_age));
  ram_sdp_split #(.DW(49)"""),
    ])
    edit("build_engine_v0_selected.v", [
        ("  output wire          selected_valid,", """  input  wire          resume_filter,
  input  wire [1:0]    insert_age,
  output wire          insert_done,
  output wire [1:0]    selected_age,
  output wire [13:0]   selected_slot,
  input  wire [13:0]   lookup_slot,
  output wire [47:0]   lookup_point,
  output wire          selected_valid,"""),
        ("  wire [NB*49-1:0]  h_rd;", """  wire [NB*49-1:0]  h_rd;
  wire [NB*2-1:0] age_rd;
  reg lookup_bank;
  always @(posedge clk) lookup_bank <= lookup_slot[13];
  assign lookup_point = lookup_bank ? h_rd[96:49] : h_rd[47:0];
  assign insert_done = (|new_v) || (|full_v) || !err_ok;
  reg [13:0] slot1, slot2, slot3, slot4, slot5;
  reg [1:0] age2, age3, age4, age5;
  assign selected_age = age5;
  assign selected_slot = slot5;"""),
        (".start(st == B_IDLE && start), .run(run)", """.start(st == B_IDLE && start && !resume_filter),
      .insert_age(insert_age), .read_age(age_rd[gb*2 +: 2]), .run(run)"""),
        ("x_h_raddr = se_s[HASH_AW-1:0];",
         "x_h_raddr = (st == B_IDLE) ? lookup_slot[12:0] : se_s[HASH_AW-1:0];"),
        ("s1v <= se_v; s1b <= sbank;", """s1v <= se_v; s1b <= sbank;
          slot1 <= {sbank[0], se_s[12:0]};
          slot2 <= slot1; slot3 <= slot2; slot4 <= slot3; slot5 <= slot4;
          age2 <= age_rd[s1b*2 +: 2]; age3 <= age2; age4 <= age3; age5 <= age4;"""),
        # Keep occupancy, local slots and hash through the first scatter.
        # A resumed filter appends only old voxels absent from the new frame.
        # All tables are cleared before accepting the next independent frame.
        ("x_o_zero = (st == PF_LD);", "x_o_zero = 1'b0;"),
        ("if (st == SC_LD) x_g_zero[sbank] = 1'b1;", ""),
        ("if (se_v) x_h_zero[sbank] = 1'b1;", ""),
        ("x_t_zero[(NB == 4) ? q_rdata[1:0] : {1'b0, q_rdata[0]}] = 1'b1;", ""),
        ("count <= 0; for (is = 0; is < NB; is = is + 1) bcount[is] <= 16'd0;",
         """if (!resume_filter) begin
            count <= 0;
            for (is = 0; is < NB; is = is + 1) bcount[is] <= 16'd0;
          end"""),
        ("st <= dirty ? B_CLEAR : F_RUN;", "st <= resume_filter ? F_RUN : B_CLEAR;"),
    ])
