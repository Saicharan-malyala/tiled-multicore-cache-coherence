`timescale 1ns/1ps
// l2_mem_adapter.sv — Bridges dir_ctrl bank port, l2_ctrl, and fpga_mem
// Fixes applied:
//   1. Honors mem_ready handshake during fill read (S_MEM_RD -> S_FILL_WAIT).
//   2. Captures fill_data once (fill_cap_q) so multi-cycle WB drain in
//      S_FILL_WAIT never overwrites fill_data with stale mem_rdata.
//   3. Uses parameterized HOME_HI in victim_addr_of.
// XC7Z020 optimization: q_wdata & wb_data stored in unreset Distributed LUTRAM.
`ifndef L2_MEM_ADAPTER_SV
`define L2_MEM_ADAPTER_SV

module l2_mem_adapter import tile_pkg::*; (
  input  logic                     clk,
  input  logic                     rst_n,
  // Directory R3 bank port
  input  logic                     dir_req_valid,
  input  logic                     dir_req_is_write,
  input  logic                     dir_req_dirty,
  input  logic [ADDR_W-1:0]        dir_req_addr,
  input  logic [LINE_BITS-1:0]     dir_req_wdata,
  input  logic [LINE_BITS/8-1:0]   dir_req_wstrb,
  output logic                     dir_rsp_valid,
  input  logic                     dir_rsp_ready,
  output logic                     dir_rsp_is_write,
  output logic [LINE_BITS-1:0]     dir_rsp_rdata,
  output logic [LINE_BITS/8-1:0]   dir_rsp_rstrb,
  output logic                     dir_rsp_rlast,
  // l2_ctrl REM port
  output logic                     rem_req_valid,
  output logic [ADDR_W-1:0]        rem_req_addr,
  output logic                     rem_req_we,
  output logic                     rem_req_dirty,
  output logic [LINE_BITS-1:0]     rem_req_wdata,
  input  logic                     rem_req_ready,
  input  logic                     rem_resp_valid,
  input  logic                     rem_resp_hit,
  input  logic [LINE_BITS-1:0]     rem_resp_data,
  input  logic                     rem_resp_dirty,
  // l2_ctrl TAP port
  output logic                     tap_req_valid,
  output logic [ADDR_W-1:0]        tap_req_addr,
  output logic                     tap_req_we,
  output logic                     tap_req_dirty,
  output logic [LINE_BITS-1:0]     tap_req_wdata,
  input  logic                     tap_req_ready,
  // l2_ctrl victim
  input  logic                     victim_valid,
  input  logic                     victim_dirty,
  input  logic [L2_ADDR_TAG_W-1:0] victim_tag,
  input  logic [ADDR_W-1:0]        victim_addr,
  input  logic [LINE_BITS-1:0]     victim_data,
  // Backing memory channel
  output logic                     mem_rd,
  output logic                     mem_wr,
  output logic [ADDR_W-1:0]        mem_addr,
  output logic [LINE_BITS-1:0]     mem_wdata,
  input  logic [LINE_BITS-1:0]     mem_rdata,
  input  logic                     mem_ready,
  output logic                     ovf
);
  localparam int QDEPTH  = 8;
  localparam int QAW     = 3;
  localparam int QCW     = 4;
  localparam int WBDEPTH = 4;
  localparam int WBAW    = 2;
  localparam int WBCW    = 3;

  logic [ADDR_W-1:0]    q_addr  [0:QDEPTH-1];
  logic                 q_we    [0:QDEPTH-1];
  logic                 q_dirty [0:QDEPTH-1];
  (* ram_style = "block" *)
  logic [LINE_BITS-1:0] q_wdata [0:QDEPTH-1];
  logic [LINE_BITS-1:0] q_wdata_bram_q;
  logic                 q_wdata_vld_q;
  logic [QAW-1:0]       q_wdata_rd_q;
  logic [QAW-1:0]       q_wr, q_rd;
  logic [QCW-1:0]       q_cnt;

  wire q_full        = (q_cnt == QCW'(QDEPTH));
  wire q_empty       = (q_cnt == '0);
  wire dir_push      = dir_req_valid && !q_full;
  wire dir_push_fail = dir_req_valid &&  q_full;

  logic [ADDR_W-1:0]    wb_addr [0:WBDEPTH-1];
  (* ram_style = "distributed" *)
  logic [LINE_BITS-1:0] wb_data [0:WBDEPTH-1];
  logic [WBAW-1:0]      wb_wr, wb_rd;
  logic [WBCW-1:0]      wb_cnt;
  logic                 wb_busy;

  wire wb_full  = (wb_cnt == WBCW'(WBDEPTH));
  wire wb_empty = (wb_cnt == '0);
  wire wb_pop   = wb_busy;

  typedef enum logic [2:0] {
    S_IDLE, S_REM_WAIT, S_MEM_RD, S_FILL_WAIT, S_INSTALL
  } state_t;
  state_t state;

  logic [ADDR_W-1:0]    cur_addr;
  logic                 cur_we;
  logic [LINE_BITS-1:0] line_buf;
  logic                 fill_captured;
  logic                 rsp_valid;

  wire rem_accept = rem_req_valid && rem_req_ready;
  wire tap_accept = tap_req_valid && tap_req_ready;





  logic                 wb_push;
  logic [ADDR_W-1:0]    wb_push_addr;
  wire [LINE_BITS-1:0]  wb_push_data = victim_data;

  always_comb begin
    wb_push      = 1'b0;
    wb_push_addr = '0;
    if (victim_valid && victim_dirty) begin
      wb_push      = 1'b1;
      wb_push_addr = victim_addr;
    end else if ((state == S_REM_WAIT) && rem_resp_valid && !cur_we &&
                 rem_resp_hit && rem_resp_dirty) begin
      wb_push      = 1'b1;
      wb_push_addr = cur_addr;
    end
  end

  wire wb_do   = wb_push && !wb_full;
  wire wb_fail = wb_push &&  wb_full;

  wire q_wdata_ready   = !q_we[q_rd] || (q_wdata_vld_q && (q_wdata_rd_q == q_rd));

  // Keep one write-back slot for the victim of the access in flight: a full
  // queue must stall the bank, never drop a dirty line.
  assign rem_req_valid = (state == S_IDLE) && !q_empty && q_wdata_ready &&
                         !rsp_valid && (wb_cnt < WBCW'(WBDEPTH-1));
  assign rem_req_addr  = q_addr[q_rd];
  assign rem_req_we    = q_we[q_rd];
  assign rem_req_dirty = q_dirty[q_rd];
  assign rem_req_wdata = q_wdata_bram_q;

  assign tap_req_valid = (state == S_INSTALL);
  assign tap_req_addr  = cur_addr;
  assign tap_req_we    = 1'b1;
  assign tap_req_dirty = 1'b0;
  assign tap_req_wdata = line_buf;

  assign mem_rd    = (state == S_MEM_RD);
  assign mem_wr    = !wb_empty && !wb_busy && !(state == S_MEM_RD);
  assign mem_addr  = mem_rd ? cur_addr : wb_addr[wb_rd];
  assign mem_wdata = wb_data[wb_rd];

  assign dir_rsp_valid = rsp_valid;
  assign dir_rsp_is_write = cur_we;
  assign dir_rsp_rdata = line_buf;
  assign dir_rsp_rstrb = '1;
  assign dir_rsp_rlast = 1'b1;

  // Unreset Block RAM (q_wdata), Distributed LUTRAM (wb_data), and single 512b line_buf
  always_ff @(posedge clk) begin
    if (dir_push) q_wdata[q_wr] <= dir_req_wdata;
    q_wdata_bram_q <= q_wdata[q_rd];
    if (wb_do)    wb_data[wb_wr] <= wb_push_data;

    if ((state == S_REM_WAIT) && rem_resp_valid && !cur_we && rem_resp_hit) begin
      line_buf <= rem_resp_data;
    end else if ((state == S_FILL_WAIT) && !fill_captured) begin
      line_buf <= mem_rdata;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      q_wr             <= '0;
      q_rd             <= '0;
      q_cnt            <= '0;
      q_wdata_vld_q    <= 1'b0;
      q_wdata_rd_q     <= '0;
      wb_wr            <= '0;
      wb_rd            <= '0;
      wb_cnt           <= '0;
      wb_busy          <= 1'b0;
      state            <= S_IDLE;
      cur_addr         <= '0;
      cur_we           <= 1'b0;
      fill_captured    <= 1'b0;
      rsp_valid        <= 1'b0;
      ovf              <= 1'b0;
      for (int i = 0; i < QDEPTH; i++) begin
        q_addr[i]  <= '0;
        q_we[i]    <= 1'b0;
        q_dirty[i] <= 1'b0;
      end
      for (int i = 0; i < WBDEPTH; i++) begin
        wb_addr[i] <= '0;
      end
    end else begin
      if (rsp_valid && dir_rsp_ready) rsp_valid <= 1'b0;
      q_wdata_rd_q  <= q_rd;
      q_wdata_vld_q <= !q_empty && !rem_accept && !(dir_push && (q_wr == q_rd));

      if (dir_push) begin
        q_addr[q_wr]  <= dir_req_addr;
        q_we[q_wr]    <= dir_req_is_write;
        q_dirty[q_wr] <= dir_req_dirty;
        q_wr          <= q_wr + 1'b1;
      end

      if (rem_accept) begin
        cur_addr         <= q_addr[q_rd];
        cur_we           <= q_we[q_rd];
        q_rd             <= q_rd + 1'b1;
        state            <= S_REM_WAIT;
      end

      q_cnt <= q_cnt + (dir_push ? 4'd1 : 4'd0) - (rem_accept ? 4'd1 : 4'd0);

      if (wb_do) begin
        wb_addr[wb_wr] <= wb_push_addr;
        wb_wr          <= wb_wr + 1'b1;
      end
      if (wb_pop) wb_rd <= wb_rd + 1'b1;
      wb_cnt  <= wb_cnt + (wb_do ? 3'd1 : 3'd0) - (wb_pop ? 3'd1 : 3'd0);
      wb_busy <= !wb_empty && !wb_busy && !(state == S_MEM_RD) && mem_ready;

      case (state)
        S_IDLE: ;
        S_REM_WAIT: begin
          if (rem_resp_valid) begin
            if (cur_we) begin
              rsp_valid <= 1'b1;
              state     <= S_IDLE;
            end else if (rem_resp_hit) begin
              rsp_valid <= 1'b1;
              state     <= S_IDLE;
            end else begin
              fill_captured <= 1'b0;
              state         <= S_MEM_RD;
            end
          end
        end
        S_MEM_RD: begin
          if (mem_ready) begin
            state <= S_FILL_WAIT;
          end
        end
        S_FILL_WAIT: begin
          if (!fill_captured) begin
            fill_captured <= 1'b1;
          end
          if (wb_empty && !wb_do && !wb_busy) begin
            state <= S_INSTALL;
          end
        end
        S_INSTALL: begin
          if (tap_req_ready) begin
            rsp_valid <= 1'b1;
            state     <= S_IDLE;
          end
        end
        default: state <= S_IDLE;
      endcase

      if (dir_push_fail || wb_fail) ovf <= 1'b1;
    end
  end

  wire _unused = &{1'b0, dir_req_wstrb, victim_tag, tap_accept, 1'b0};
endmodule

`endif
