`timescale 1ns/1ps
// core_proc.sv — CORE (Stimulus / Processor) block matching LLD specification
// Implements exact Core <-> L1 interface:
//   req_valid, req_ready, req_type[1:0] (CORE_LOAD/STORE/FLUSH), req_addr[31:0],
//   req_wdata[63:0] (+ full-line req_wline[511:0]), rsp_valid, rsp_rdata[63:0],
//   rsp_hit, rsp_ack.
// When SELF_TEST=1, runs an autonomous 3-step MESI coherence self-test honoring
// req_ready and validating rsp_ack/rsp_hit; when SELF_TEST=0, forwards ext_req_*.
`ifndef CORE_PROC_SV
`define CORE_PROC_SV

module core_proc import tile_pkg::*; #(
  parameter bit [TILE_ID_W-1:0] TILE_ID        = '0,
  parameter bit                 SELF_TEST      = 1'b0,
  parameter int                 TIMEOUT_CYCLES = 512
) (
  input  logic                  clk,
  input  logic                  rst_n,
  // External testbench/stimulus override (active when SELF_TEST == 0)
  input  logic                  ext_req_valid,
  input  core_req_e             ext_req_type,
  input  logic [ADDR_W-1:0]     ext_req_addr,
  input  logic [63:0]           ext_req_wdata,
  input  logic [LINE_BITS-1:0]  ext_req_wline,
  input  logic                  ext_evict_valid,
  // Core <-> L1 Cache interface (exact LLD ports)
  output logic                  req_valid,
  input  logic                  req_ready,
  output core_req_e             req_type,
  output logic                  req_is_write,
  output logic [ADDR_W-1:0]     req_addr,
  output logic [63:0]           req_wdata,
  output logic [LINE_BITS-1:0]  req_wline,
  output logic                  evict_valid,
  input  logic                  rsp_valid,
  input  logic [63:0]           rsp_rdata,
  input  logic [LINE_BITS-1:0]  rsp_line,
  input  logic                  rsp_hit,
  input  logic                  rsp_ack,
  // Self-test status outputs
  output logic [2:0]            demo_state_o,
  output logic                  demo_done,
  output logic                  demo_fail,
  output logic                  chk_data,
  output logic                  chk_miss
);

  localparam logic [ADDR_W-1:0]    DEMO_ADDR_A  = 32'h0000_0040 + (32'(TILE_ID) << 11);
  localparam logic [ADDR_W-1:0]    DEMO_ADDR_B  = 32'h0000_0080 + (32'(TILE_ID) << 11);
  localparam logic [63:0]          DEMO_WORD    = 64'hA5A5_5A5A_1234_5678 ^ {56'd0, 6'd0, TILE_ID};
  localparam logic [LINE_BITS-1:0] DEMO_PATTERN = {8{DEMO_WORD}};

  typedef enum logic [2:0] {
    D_IDLE     = 3'd0,
    D_WR_REQ   = 3'd1,
    D_WR_WAIT  = 3'd2,
    D_RD1_REQ  = 3'd3,
    D_RD1_WAIT = 3'd4,
    D_RD2_REQ  = 3'd5,
    D_RD2_WAIT = 3'd6,
    D_DONE     = 3'd7
  } demo_state_t;

  demo_state_t state;
  logic [15:0] timer;

  assign demo_state_o = state;

  generate
    if (SELF_TEST) begin : g_selftest
      wire rsp_data_ok = rsp_valid && rsp_ack && (rsp_rdata == DEMO_WORD) && (rsp_line == DEMO_PATTERN) && rsp_hit;
      wire rsp_miss_ok = rsp_valid && rsp_ack && (rsp_rdata == 64'd0) && (rsp_line == '0) && !rsp_hit;

      always_comb begin
        req_valid    = 1'b0;
        req_type     = CORE_LOAD;
        req_is_write = 1'b0;
        req_addr     = '0;
        req_wdata    = '0;
        req_wline    = '0;
        evict_valid  = 1'b0;
        case (state)
          D_WR_REQ: begin
            req_valid    = 1'b1;
            req_type     = CORE_STORE;
            req_is_write = 1'b1;
            req_addr     = DEMO_ADDR_A;
            req_wdata    = DEMO_WORD;
            req_wline    = DEMO_PATTERN;
          end
          D_RD1_REQ: begin
            req_valid = 1'b1;
            req_type  = CORE_LOAD;
            req_addr  = DEMO_ADDR_A;
          end
          D_RD2_REQ: begin
            req_valid = 1'b1;
            req_type  = CORE_LOAD;
            req_addr  = DEMO_ADDR_B;
          end
          default: ;
        endcase
      end

      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          state     <= D_IDLE;
          timer     <= '0;
          demo_done <= 1'b0;
          demo_fail <= 1'b0;
          chk_data  <= 1'b0;
          chk_miss  <= 1'b0;
        end else begin
          case (state)
            D_IDLE: state <= D_WR_REQ;
            D_WR_REQ: begin
              if (req_ready) begin
                timer <= '0;
                state <= D_WR_WAIT;
              end
            end
            D_WR_WAIT: begin
              if (rsp_valid && rsp_ack) state <= D_RD1_REQ;
              else if (timer == 16'(TIMEOUT_CYCLES)) begin
                demo_fail <= 1'b1;
                state     <= D_DONE;
              end else timer <= timer + 16'd1;
            end
            D_RD1_REQ: begin
              if (req_ready) begin
                timer <= '0;
                state <= D_RD1_WAIT;
              end
            end
            D_RD1_WAIT: begin
              if (rsp_valid) begin
                chk_data <= rsp_data_ok;
                state    <= D_RD2_REQ;
              end else if (timer == 16'(TIMEOUT_CYCLES)) begin
                demo_fail <= 1'b1;
                state     <= D_DONE;
              end else timer <= timer + 16'd1;
            end
            D_RD2_REQ: begin
              if (req_ready) begin
                timer <= '0;
                state <= D_RD2_WAIT;
              end
            end
            D_RD2_WAIT: begin
              if (rsp_valid) begin
                chk_miss <= rsp_miss_ok;
                state    <= D_DONE;
              end else if (timer == 16'(TIMEOUT_CYCLES)) begin
                demo_fail <= 1'b1;
                state     <= D_DONE;
              end else timer <= timer + 16'd1;
            end
            D_DONE: demo_done <= 1'b1;
            default: state <= D_IDLE;
          endcase
        end
      end
      wire _unused_st = &{1'b0, ext_req_valid, ext_req_type, ext_req_addr,
                          ext_req_wdata, ext_req_wline, ext_evict_valid, 1'b0};
    end else begin : g_ext
      assign req_valid    = ext_req_valid;
      assign req_type     = ext_req_type;
      assign req_is_write = (ext_req_type == CORE_STORE);
      assign req_addr     = ext_req_addr;
      assign req_wdata    = ext_req_wdata;
      assign req_wline    = (ext_req_wline != '0) ? ext_req_wline : {8{ext_req_wdata}};
      assign evict_valid  = ext_evict_valid || (ext_req_valid && (ext_req_type == CORE_FLUSH));
      assign state        = D_IDLE;
      assign timer        = '0;
      assign demo_done    = 1'b0;
      assign demo_fail    = 1'b0;
      assign chk_data     = 1'b0;
      assign chk_miss     = 1'b0;
      wire _unused_ext = &{1'b0, clk, rst_n, timer, req_ready, rsp_valid,
                           rsp_rdata, rsp_line, rsp_hit, rsp_ack, 1'b0};
    end
  endgenerate
endmodule

`endif
