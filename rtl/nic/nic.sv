`timescale 1ns/1ps
// nic.sv — Network Interface Controller (4-VC packetizer, credit counter, reassembler)
// XC7Z020 optimization: txf and rxf FIFOs stored in unreset Distributed LUTRAM.
`ifndef NIC_SV
`define NIC_SV

module nic import tile_pkg::*; (
  input  logic                                clk,
  input  logic                                rst_n,
  input  logic [TILE_ID_W-1:0]                tile_id,
  // Local tile TX message input
  input  logic                                in_valid,
  output logic                                in_ready,
  input  logic [3:0]                          in_msg,
  input  logic [TILE_ID_W-1:0]                in_dst,
  input  logic [ADDR_W-1:0]                   in_addr,
  input  logic [LINE_BITS-1:0]                in_data,
  input  logic                                in_we,
  input  logic                                in_excl,
  // Router LOCAL input
  output logic                                tx_valid,
  input  logic                                tx_ready,
  output logic [FLIT_W-1:0]                   tx_flit,
  output logic [1:0]                          tx_vc,
  input  logic [NUM_VCS-1:0]                  credit_ret,
  // Router LOCAL output (optional if mux is direct)
  input  logic                                rx_valid,
  output logic                                rx_ready,
  input  logic [FLIT_W-1:0]                   rx_flit,
  input  logic [1:0]                          rx_vc,
  // Reassembled message
  output logic                                msg_valid,
  output logic [3:0]                          msg_msg,
  output logic [TILE_ID_W-1:0]                msg_src,
  output logic [ADDR_W-1:0]                   msg_addr,
  output logic [LINE_BITS-1:0]                msg_data,
  output logic                                msg_we,
  output logic                                msg_excl,
  // Status
  output logic [NUM_VCS-1:0][CREDIT_W-1:0]    credit_o,
  output logic                                len_mismatch_o,
  output logic                                vc_mismatch_o
);

  function automatic msg_type_t msg_of(input logic [3:0] raw);
    msg_of = decode_msg(raw);
  endfunction

  function automatic logic [FLIT_W-1:0] mk_hdr(
    input logic [3:0]           m,
    input logic [TILE_ID_W-1:0] dst,
    input logic [TILE_ID_W-1:0] src,
    input logic [ADDR_W-1:0]    a,
    input logic                 we,
    input logic                 excl
  );
    logic [1:0] vc;
    logic [5:0] len;
    vc  = msg_to_vc(msg_type_t'(m));
    len = msg_to_len(msg_type_t'(m));
    mk_hdr = '0;
    mk_hdr[HDR_DEST_HI:HDR_DEST_LO] = {{(8-TILE_ID_W){1'b0}}, dst};
    mk_hdr[HDR_SRC_HI:HDR_SRC_LO]   = {{(8-TILE_ID_W){1'b0}}, src};
    mk_hdr[HDR_MSG_HI:HDR_MSG_LO]   = m;
    mk_hdr[HDR_VC_HI:HDR_VC_LO]     = vc;
    mk_hdr[HDR_HEAD]                = 1'b1;
    mk_hdr[HDR_TAIL]                = (len == 6'd1);
    mk_hdr[HDR_WE]                  = we;
    mk_hdr[HDR_EXCL]                = excl;
    mk_hdr[HDR_LEN_HI:HDR_LEN_LO]   = len;
    mk_hdr[HDR_ADDR_HI:HDR_ADDR_LO] = a;
  endfunction

  localparam int TXD   = VC_DEPTH;
  localparam int RXD   = VC_DEPTH;
  localparam int ACC_W = LINE_BITS - 64;

  // Unreset Distributed LUTRAM FIFOs
  (* ram_style = "distributed" *)
  logic [FLIT_W-1:0] txf [0:(NUM_VCS*TXD)-1];
  logic [1:0]        tx_wr [NUM_VCS];
  logic [1:0]        tx_rd [NUM_VCS];
  logic [2:0]        tx_cnt [NUM_VCS];

  logic                 tx_busy;
  logic [3:0]           tx_msg;
  logic [TILE_ID_W-1:0] tx_dst;
  logic [ADDR_W-1:0]    tx_addr;
  logic [LINE_BITS-1:0] tx_data;
  logic                 tx_we, tx_excl;
  logic [1:0]           tx_cur_vc;
  logic [5:0]           tx_len;
  logic [5:0]           tx_idx;

  logic [FLIT_W-1:0] tx_push_flit;
  logic              tx_push;
  logic              tx_fire;

  logic [NUM_VCS-1:0][CREDIT_W-1:0] credit;
  logic [NUM_VCS-1:0][CREDIT_W-1:0] credit_next;

  (* ram_style = "distributed" *)
  logic [FLIT_W-1:0] rxf [0:(NUM_VCS*RXD)-1];
  logic [1:0]        rx_wr [NUM_VCS];
  logic [1:0]        rx_rd [NUM_VCS];
  logic [2:0]        rx_cnt [NUM_VCS];

  logic                 rx_active;
  logic                 rx_drop;
  logic [1:0]           rx_cur_vc;
  logic [5:0]           rx_rem;
  logic [3:0]           rx_msg;
  logic [TILE_ID_W-1:0] rx_src;
  logic [ADDR_W-1:0]    rx_addr;
  logic                 rx_we, rx_excl;
  logic [ACC_W-1:0]     rx_acc;

  logic [1:0]        rx_pop_vc;
  logic              rx_pop;
  logic [FLIT_W-1:0] rx_pop_flit;
  logic              tx_vc_bad_q, rx_vc_bad_q;

  always_comb begin
    tx_push_flit = '0;
    if (tx_idx == 6'd0) begin
      tx_push_flit = mk_hdr(tx_msg, tx_dst, tile_id, tx_addr, tx_we, tx_excl);
    end else begin
      case (tx_idx)
        6'd1: tx_push_flit = tx_data[ 63:  0];
        6'd2: tx_push_flit = tx_data[127: 64];
        6'd3: tx_push_flit = tx_data[191:128];
        6'd4: tx_push_flit = tx_data[255:192];
        6'd5: tx_push_flit = tx_data[319:256];
        6'd6: tx_push_flit = tx_data[383:320];
        6'd7: tx_push_flit = tx_data[447:384];
        6'd8: tx_push_flit = tx_data[511:448];
        default: ;
      endcase
    end
  end

  assign tx_push = tx_busy && (tx_cnt[tx_cur_vc] < 3'd4);

  always_comb begin
    if      ((tx_cnt[VC_RESP] != 3'd0) && (credit[VC_RESP] != CREDIT_W'(0))) tx_vc = VC_RESP;
    else if ((tx_cnt[VC_INV]  != 3'd0) && (credit[VC_INV]  != CREDIT_W'(0))) tx_vc = VC_INV;
    else if ((tx_cnt[VC_FWD]  != 3'd0) && (credit[VC_FWD]  != CREDIT_W'(0))) tx_vc = VC_FWD;
    else if ((tx_cnt[VC_REQ]  != 3'd0) && (credit[VC_REQ]  != CREDIT_W'(0))) tx_vc = VC_REQ;
    else if (tx_cnt[VC_RESP] != 3'd0)                                        tx_vc = VC_RESP;
    else if (tx_cnt[VC_INV]  != 3'd0)                                        tx_vc = VC_INV;
    else if (tx_cnt[VC_FWD]  != 3'd0)                                        tx_vc = VC_FWD;
    else                                                                     tx_vc = VC_REQ;
  end

  assign tx_flit  = txf[{tx_vc, tx_rd[tx_vc]}];
  assign tx_valid = (tx_cnt[tx_vc] != 3'd0) && (credit[tx_vc] != CREDIT_W'(0));
  assign tx_fire  = tx_valid && tx_ready;
  assign in_ready = !tx_busy;

  always_comb begin
    for (int v = 0; v < NUM_VCS; v++) begin
      credit_next[v] = credit[v];
      if (tx_fire && (tx_vc == 2'(v)))
        credit_next[v] = credit_next[v] - CREDIT_W'(1);
      if (credit_ret[v] && (credit_next[v] < CREDIT_W'(VC_DEPTH)))
        credit_next[v] = credit_next[v] + CREDIT_W'(1);
    end
  end
  assign credit_o = credit;

  assign rx_ready = (rx_cnt[rx_vc] < 3'd4);

  always_comb begin
    rx_pop_vc = VC_REQ;
    rx_pop    = 1'b0;
    if (rx_active || rx_drop) begin
      if (rx_cnt[rx_cur_vc] != 3'd0) begin
        rx_pop_vc = rx_cur_vc;
        rx_pop    = 1'b1;
      end
    end else begin
      if      (rx_cnt[VC_RESP] != 3'd0) begin rx_pop_vc = VC_RESP; rx_pop = 1'b1; end
      else if (rx_cnt[VC_INV]  != 3'd0) begin rx_pop_vc = VC_INV;  rx_pop = 1'b1; end
      else if (rx_cnt[VC_FWD]  != 3'd0) begin rx_pop_vc = VC_FWD;  rx_pop = 1'b1; end
      else if (rx_cnt[VC_REQ]  != 3'd0) begin rx_pop_vc = VC_REQ;  rx_pop = 1'b1; end
    end
  end
  assign rx_pop_flit = rxf[{rx_pop_vc, rx_rd[rx_pop_vc]}];

  // Unreset LUTRAM writes for txf & rxf
  always_ff @(posedge clk) begin
    if (!(in_valid && in_ready) && tx_push)
      txf[{tx_cur_vc, tx_wr[tx_cur_vc]}] <= tx_push_flit;
    if (rx_valid && rx_ready)
      rxf[{rx_vc, rx_wr[rx_vc]}] <= rx_flit;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_busy     <= 1'b0;
      tx_msg      <= '0;
      tx_dst      <= '0;
      tx_addr     <= '0;
      tx_data     <= '0;
      tx_we       <= 1'b0;
      tx_excl     <= 1'b0;
      tx_cur_vc   <= VC_REQ;
      tx_len      <= 6'd1;
      tx_idx      <= 6'd0;
      tx_vc_bad_q <= 1'b0;
      for (int v = 0; v < NUM_VCS; v++) begin
        tx_wr[v]  <= '0;
        tx_rd[v]  <= '0;
        tx_cnt[v] <= '0;
        credit[v] <= CREDIT_W'(VC_DEPTH);
      end
    end else begin
      if (in_valid && in_ready) begin
        tx_busy   <= 1'b1;
        tx_msg    <= in_msg;
        tx_dst    <= in_dst;
        tx_addr   <= in_addr;
        tx_data   <= in_data;
        tx_we     <= in_we;
        tx_excl   <= in_excl;
        tx_cur_vc <= msg_to_vc(msg_type_t'(in_msg));
        tx_len    <= msg_to_len(msg_type_t'(in_msg));
        tx_idx    <= 6'd0;
      end else if (tx_push) begin
        tx_wr[tx_cur_vc] <= tx_wr[tx_cur_vc] + 2'd1;
        if (tx_idx == 6'd0 &&
            (tx_push_flit[HDR_VC_HI:HDR_VC_LO] !=
             msg_to_vc(msg_type_t'(tx_push_flit[HDR_MSG_HI:HDR_MSG_LO]))))
          tx_vc_bad_q <= 1'b1;
        if (tx_idx + 6'd1 >= tx_len) tx_busy <= 1'b0;
        else                         tx_idx  <= tx_idx + 6'd1;
      end

      for (int v = 0; v < NUM_VCS; v++) begin
        tx_cnt[v] <= tx_cnt[v]
                   + ((!(in_valid && in_ready) && tx_push && (tx_cur_vc == 2'(v))) ? 3'd1 : 3'd0)
                   - ((tx_fire && (tx_vc == 2'(v))) ? 3'd1 : 3'd0);
      end
      if (tx_fire) tx_rd[tx_vc] <= tx_rd[tx_vc] + 2'd1;
      for (int v = 0; v < NUM_VCS; v++) credit[v] <= credit_next[v];
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_active      <= 1'b0;
      rx_drop        <= 1'b0;
      rx_cur_vc      <= VC_REQ;
      rx_rem         <= 6'd0;
      rx_msg         <= '0;
      rx_src         <= '0;
      rx_addr        <= '0;
      rx_we          <= 1'b0;
      rx_excl        <= 1'b0;
      rx_acc         <= '0;
      rx_vc_bad_q    <= 1'b0;
      len_mismatch_o <= 1'b0;
      msg_valid      <= 1'b0;
      msg_msg        <= '0;
      msg_src        <= '0;
      msg_addr       <= '0;
      msg_data       <= '0;
      msg_we         <= 1'b0;
      msg_excl       <= 1'b0;
      for (int v = 0; v < NUM_VCS; v++) begin
        rx_wr[v]  <= '0;
        rx_rd[v]  <= '0;
        rx_cnt[v] <= '0;
      end
    end else begin
      msg_valid <= 1'b0;
      if (rx_valid && rx_ready) rx_wr[rx_vc] <= rx_wr[rx_vc] + 2'd1;
      for (int v = 0; v < NUM_VCS; v++) begin
        rx_cnt[v] <= rx_cnt[v]
                   + ((rx_valid && rx_ready && (rx_vc == 2'(v))) ? 3'd1 : 3'd0)
                   - ((rx_pop && (rx_pop_vc == 2'(v))) ? 3'd1 : 3'd0);
      end
      if (rx_pop) rx_rd[rx_pop_vc] <= rx_rd[rx_pop_vc] + 2'd1;

      if (rx_pop) begin
        if (!rx_active && !rx_drop) begin
          if (rx_pop_flit[HDR_HEAD]) begin
            if ((rx_pop_vc != msg_to_vc(msg_of(rx_pop_flit[HDR_MSG_HI:HDR_MSG_LO]))) ||
                (rx_pop_flit[HDR_VC_HI:HDR_VC_LO] != msg_to_vc(msg_of(rx_pop_flit[HDR_MSG_HI:HDR_MSG_LO])))) begin
              rx_vc_bad_q <= 1'b1;
              rx_drop     <= 1'b1;
              rx_cur_vc   <= rx_pop_vc;
              rx_rem      <= (rx_pop_flit[HDR_LEN_HI:HDR_LEN_LO] > 6'd1)
                           ? (rx_pop_flit[HDR_LEN_HI:HDR_LEN_LO] - 6'd1) : 6'd0;
            end else if (rx_pop_flit[HDR_LEN_HI:HDR_LEN_LO] != msg_to_len(msg_of(rx_pop_flit[HDR_MSG_HI:HDR_MSG_LO]))) begin
              len_mismatch_o <= 1'b1;
              rx_drop        <= 1'b1;
              rx_cur_vc      <= rx_pop_vc;
              rx_rem         <= (rx_pop_flit[HDR_LEN_HI:HDR_LEN_LO] > 6'd1)
                              ? (rx_pop_flit[HDR_LEN_HI:HDR_LEN_LO] - 6'd1) : 6'd0;
            end else if (rx_pop_flit[HDR_LEN_HI:HDR_LEN_LO] == 6'd1) begin
              msg_valid <= 1'b1;
              msg_msg   <= msg_of(rx_pop_flit[HDR_MSG_HI:HDR_MSG_LO]);
              msg_src   <= rx_pop_flit[HDR_SRC_LO +: TILE_ID_W];
              msg_addr  <= rx_pop_flit[HDR_ADDR_HI:HDR_ADDR_LO];
              msg_data  <= '0;
              msg_we    <= rx_pop_flit[HDR_WE];
              msg_excl  <= rx_pop_flit[HDR_EXCL];
            end else begin
              rx_active <= 1'b1;
              rx_cur_vc <= rx_pop_vc;
              rx_rem    <= rx_pop_flit[HDR_LEN_HI:HDR_LEN_LO] - 6'd1;
              rx_msg    <= msg_of(rx_pop_flit[HDR_MSG_HI:HDR_MSG_LO]);
              rx_src    <= rx_pop_flit[HDR_SRC_LO +: TILE_ID_W];
              rx_addr   <= rx_pop_flit[HDR_ADDR_HI:HDR_ADDR_LO];
              rx_we     <= rx_pop_flit[HDR_WE];
              rx_excl   <= rx_pop_flit[HDR_EXCL];
              rx_acc    <= '0;
            end
          end
        end else if (rx_active) begin
          if (rx_rem <= 6'd1) begin
            msg_valid <= 1'b1;
            msg_msg   <= rx_msg;
            msg_src   <= rx_src;
            msg_addr  <= rx_addr;
            msg_data  <= {rx_pop_flit[63:0], rx_acc};
            msg_we    <= rx_we;
            msg_excl  <= rx_excl;
            rx_active <= 1'b0;
          end else begin
            rx_acc <= {rx_pop_flit[63:0], rx_acc[ACC_W-1:64]};
            rx_rem <= rx_rem - 6'd1;
          end
        end else begin
          if (rx_rem <= 6'd1) rx_drop <= 1'b0;
          else                rx_rem  <= rx_rem - 6'd1;
        end
      end
    end
  end

  assign vc_mismatch_o = tx_vc_bad_q | rx_vc_bad_q;
endmodule

`endif
