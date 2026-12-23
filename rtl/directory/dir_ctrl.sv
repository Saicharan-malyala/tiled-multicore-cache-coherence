`timescale 1ns/1ps
// dir_ctrl.sv — 8-set x 4-way set-associative directory controller (2x2 MESI)
// XC7Z020 optimizations applied:
//   1. Replaced 32-entry fully-associative CAM + O(N^2) age tournament (141 LUT levels,
//      -113 ns WNS) with 8-set x 4-way Tree-PLRU set-associative directory matching l2_bank.
//   2. Moved 16x512 rxq_data to Simple-Dual-Port Block RAM (RAMB36E1) with clean 1-cycle
//      fetch guard for 9-flit payloads (1-flit control packets bypass wait with 0 penalty).
//   3. Strict msg_type_t / decode_msg typing removes all Vivado XSIM VRFC 10-2649 warnings.
`ifndef DIR_CTRL_SV
`define DIR_CTRL_SV

module dir_ctrl import tile_pkg::*; #(
  parameter logic DMA_EN   = 1'b0,
  parameter logic PROBE_EN = 1'b1
) (
  input  logic                          clk,
  input  logic                          rst_n,
  input  logic [TILE_ID_W-1:0]          tile_id,
  // R3 bank port -> l2_mem_adapter
  output logic                          bank_req_valid,
  output logic                          bank_req_is_write,
  output logic                          bank_req_dirty,
  output logic [ADDR_W-1:0]             bank_req_addr,
  output logic [LINE_BITS-1:0]          bank_req_wdata,
  output logic [LINE_BITS/8-1:0]        bank_req_wstrb,
  output bank_src_e                     bank_req_source,
  input  logic                          bank_rsp_valid,
  input  logic                          bank_rsp_is_write,
  output logic                          bank_rsp_ready,
  input  logic [LINE_BITS-1:0]          bank_rsp_rdata,
  input  logic [LINE_BITS/8-1:0]        bank_rsp_rstrb,
  input  logic                          bank_rsp_rlast,
  // NoC port
  input  logic                          noc_req_valid,
  input  logic [FLIT_W-1:0]             noc_req_flit,
  output logic                          noc_rsp_valid,
  output logic [FLIT_W-1:0]             noc_rsp_flit,
  // Observability
  output dir_state_t                    dir_state_o,
  output logic [TILE_ID_W-1:0]          owner_o,
  output logic [TILE_COUNT-1:0]         sharers_o,
  output logic [ADDR_W-1:0]             dline_o,
  output pending_op_t                   pending_op_o,
  output logic [TILE_ID_W-1:0]          req_tile_o,
  output logic                          rxq_empty_o,
  output logic [NUM_VCS-1:0][7:0]       rx_vc_occ_o,
  output msg_type_t                     rx_msg_o,
  output logic [TILE_ID_W-1:0]          rx_src_o,
  output logic                          rx_oflow_o,
  output logic                          tx_oflow_o,
  output logic                          dtr_busy,
  output logic                          valid_o,
  input  logic [4:0]                    dir_probe_idx,
  output logic [31:0]                   dir_probe_word,
  output logic [31:0]                   dir_probe_tag
);

  localparam int DIR_SETS      = L2_SETS;                          // 8
  localparam int DIR_WAYS      = L2_WAYS;                          // 4
  localparam int SET_W         = L2_SET_W;                         // 3
  localparam int WAY_W         = $clog2(DIR_WAYS);                 // 2
  localparam int DIR_VALID_BIT = 3 + TILE_ID_W + TILE_COUNT;
  localparam int TAG_W         = (ADDR_W - L2_SET_HI - 1) + L1_SET_W; // 23 bits
  localparam int LADDR_W       = ADDR_W - OFFSET_W;                    // 26 bits (64B line addr)
  localparam int TX_DEPTH      = 4;
  localparam int RXQ_DEPTH     = 4;

  // Active directory state
  dir_state_t            state, state_d;
  logic                  valid, valid_d;
  logic [ADDR_W-1:0]     dline, dline_d;
  logic [TILE_ID_W-1:0]  owner, owner_d;
  logic [TILE_COUNT-1:0] sharers, sharers_d;
  pending_op_t           pending_op, pending_op_d;
  logic [TILE_ID_W-1:0]  req_tile, req_tile_d;
  logic [1:0]            phase, phase_d;
  logic [TILE_COUNT-1:0] inv_mask, inv_mask_d;
  // INV bookkeeping: sent this transaction, and tiles released by PUTS/PUTM whose
  // INVACK may still be in flight (a duplicate that must never count again).
  logic [TILE_COUNT-1:0] inv_sent_mask, inv_sent_mask_d;
  logic [TILE_COUNT-1:0] dup_mask, dup_mask_d;
  logic                  data_sent, data_sent_d;
  logic                  serving, serving_d;

  // 8-set x 4-way Directory Metadata in unreset 8x34 LUTRAMs + 32-bit reset ent_busy FFs
  localparam int DIR_META_W = 1 + TAG_W + DIR_USED_W; // {dirty(1), tag(23), word(10)} = 34
  logic                  ent_busy   [DIR_SETS][DIR_WAYS];
  logic [PLRU_BITS-1:0]  ent_plru   [DIR_SETS];
  logic [4:0]            cur_idx, cur_idx_d; // {set[2:0], way[1:0]}
  logic [DIR_META_W-1:0] way_meta_rd  [DIR_WAYS];
  logic [DIR_META_W-1:0] probe_meta_rd[DIR_WAYS];

  wire [SET_W-1:0] cur_set_d = cur_idx_d[4:2];
  wire [WAY_W-1:0] cur_way_d = cur_idx_d[1:0];

  logic                  sw_load, sw_load_d;
  logic [LADDR_W-1:0]    sw_laddr, sw_laddr_d;
  logic [4:0]            sw_idx, sw_idx_d;
  logic                  sw_found, sw_found_d;
  logic [DIR_META_W-1:0] sw_meta_q;
  logic                  touch;
  logic [4:0]            touch_idx;

  // DIR_EVICT sub-FSM
  evict_sub_t            evict_sub, evict_sub_d;
  logic [ADDR_W-1:0]     v_addr, v_addr_d;
  logic [TILE_ID_W-1:0]  v_owner, v_owner_d;
  logic [TILE_COUNT-1:0] v_sharers, v_sharers_d;
  logic                  v_dirty, v_dirty_d;
  logic                  v_inv_sent, v_inv_sent_d;
  logic                  line_dirty, line_dirty_d;

  // Bank request/response scoreboard: the bank port has no transaction tag, so
  // a read may only consume the response when it is the last one outstanding.
  logic [1:0]            iss_n; // declared before retry_cycle uses it
  logic [3:0]            bank_pending;
  logic                  bank_rsp_used;
  // Responses return in order and each carries its request type.  Only read
  // data is ever needed by the FSM; write acks and unneeded reads are retired.
  wire                   bank_rsp_rd   = bank_rsp_valid && !bank_rsp_is_write;

  // TX engine
  msg_type_t             txq_msg   [TX_DEPTH];
  logic [TILE_ID_W-1:0]  txq_dst   [TX_DEPTH];
  logic [LADDR_W-1:0]    txq_laddr [TX_DEPTH];
  (* ram_style = "distributed" *)
  logic [LINE_BITS-1:0]  txq_data [0:TX_DEPTH-1];
  logic                  txq_we   [TX_DEPTH];
  logic                  txq_excl [TX_DEPTH];

  logic [$clog2(TX_DEPTH)-1:0] tx_wr, tx_rd;
  logic [2:0]            tx_cnt;
  logic                  tx_busy;
  logic [3:0]            tx_flt;
  logic [5:0]            tx_len;
  msg_type_t             tx_cur_msg;
  logic [TILE_ID_W-1:0]  tx_cur_dst;
  logic [LADDR_W-1:0]    tx_cur_laddr;
  logic [LINE_BITS-1:0]  tx_cur_data;

  // TX capacity & retire
  logic [2:0] tx_free;
  logic       tx_push_ok;
  logic       tx_pop;

  assign tx_pop     = tx_busy && ({2'b00, tx_flt} == (tx_len - 6'd1));
  assign tx_free    = 3'(TX_DEPTH) - tx_cnt + (tx_pop ? 3'd1 : 3'd0);
  assign tx_push_ok = (iss_n != 2'd0) && ({1'b0, iss_n} <= tx_free);
  wire                   retry_cycle   = (iss_n != 2'd0) && !({1'b0,iss_n} <= tx_free);
  // Hold a needed read response until its send fits in the TX queue.
  assign bank_rsp_ready = bank_rsp_valid &&
                          (bank_rsp_is_write || !bank_rsp_used ||
                           (!retry_cycle && (tx_push_ok || (iss_n == 2'd0))));
  logic                  tx_cur_we, tx_cur_excl;

  msg_type_t             iss0_msg,   iss1_msg;
  logic [TILE_ID_W-1:0]  iss0_dst,   iss1_dst;
  logic [LADDR_W-1:0]    iss0_laddr, iss1_laddr;
  logic                  iss0_we, iss1_we, iss0_excl, iss1_excl;
  logic                  iss_data_is_bank;

  // Per-VC RX mailboxes: 8x 16x64 BRAM lanes, 16x33 rxq_meta_ram in LUTRAM
  localparam int RX_META_W = 4 + TILE_ID_W + 1 + LADDR_W; // {msg(4), src(2), we(1), laddr(26)} = 33
  (* ram_style = "distributed" *)
  logic [RX_META_W-1:0]  rxq_meta_ram [0:(4*RXQ_DEPTH)-1];
  logic [LINE_BITS-1:0]  rx_bram_rd_q;
  logic                  rx_bram_vld_q;
  logic [3:0]            rx_bram_slot_q;
  logic [$clog2(RXQ_DEPTH)-1:0] rxq_wr [4], rxq_rd [4];
  logic [2:0]            rxq_cnt [4];
  logic                  rxq_empty;
  vc_id_t                h_vc, rx_push_vc;
  msg_type_t             h_msg;
  logic [TILE_ID_W-1:0]  h_src;
  logic [LADDR_W-1:0]    h_laddr;
  logic [ADDR_W-1:0]     h_addr;
  logic [LINE_BITS-1:0]  h_data;
  logic                  h_we;

  logic                  rx_active;
  logic [3:0]            rx_flt;
  msg_type_t             rx_hdr_msg;
  logic [TILE_ID_W-1:0]  rx_hdr_src;
  logic [LADDR_W-1:0]    rx_hdr_laddr;
  logic                  rx_hdr_we, rx_hdr_excl;
  logic                  rx_publish;
  logic                  rx_unblock_stale;

  // Duplicate DATAFWD guard
  logic                   dfw_guard_valid, dfw_guard_valid_d;
  logic [LADDR_W-1:0]     dfw_guard_laddr, dfw_guard_laddr_d;
  logic [TILE_COUNT-1:0]  dfw_guard_src_mask, dfw_guard_src_mask_d;
  logic                   dfw_dup;
  logic [TILE_COUNT-1:0]  dfw_src_bit;
  assign dfw_src_bit = {{(TILE_COUNT-1){1'b0}}, 1'b1} << h_src;

  function automatic logic [TAG_W-1:0] tag_of(
    input logic [ADDR_W-L2_SET_HI-2:0] hi,
    input logic [L1_SET_W-1:0]         lo
  );
    tag_of = {hi, lo};
  endfunction

  function automatic logic [ADDR_W-1:0] addr_of(
    input logic [TAG_W-1:0] t,
    input logic [SET_W-1:0] s
  );
    addr_of = {t[TAG_W-1:L1_SET_W], s, t[L1_SET_W-1:0], {OFFSET_W{1'b0}}};
  endfunction

  function automatic logic [PLRU_BITS-1:0] plru_mru(
    input logic [PLRU_BITS-1:0] cur,
    input logic [WAY_W-1:0]     way
  );
    plru_mru = cur;
    case (way)
      WAY_W'(0): begin plru_mru[PLRU_BITS-1] = 1'b1; plru_mru[1] = 1'b1; end
      WAY_W'(1): begin plru_mru[PLRU_BITS-1] = 1'b1; plru_mru[1] = 1'b0; end
      WAY_W'(2): begin plru_mru[PLRU_BITS-1] = 1'b0; plru_mru[0] = 1'b1; end
      default:   begin plru_mru[PLRU_BITS-1] = 1'b0; plru_mru[0] = 1'b0; end
    endcase
  endfunction

  function automatic logic [WAY_W-1:0] plru_vic(input logic [PLRU_BITS-1:0] cur);
    if (cur[PLRU_BITS-1])
      plru_vic = cur[0] ? WAY_W'(3) : WAY_W'(2);
    else
      plru_vic = cur[1] ? WAY_W'(1) : WAY_W'(0);
  endfunction

  function automatic logic [FLIT_W-1:0] mk_hdr(
    input msg_type_t            m,
    input logic [TILE_ID_W-1:0] dst,
    input logic [ADDR_W-1:0]    a,
    input logic                 we,
    input logic                 excl
  );
    mk_hdr = '0;
    mk_hdr[HDR_DEST_HI:HDR_DEST_LO] = {{(8-TILE_ID_W){1'b0}}, dst};
    mk_hdr[HDR_SRC_HI:HDR_SRC_LO]   = {{(8-TILE_ID_W){1'b0}}, tile_id};
    mk_hdr[HDR_MSG_HI:HDR_MSG_LO]   = m;
    mk_hdr[HDR_VC_HI:HDR_VC_LO]     = msg_to_vc(m);
    mk_hdr[HDR_HEAD]                = 1'b1;
    mk_hdr[HDR_TAIL]                = (msg_to_len(m) == 6'd1);
    mk_hdr[HDR_WE]                  = we;
    mk_hdr[HDR_EXCL]                = excl;
    mk_hdr[HDR_LEN_HI:HDR_LEN_LO]   = msg_to_len(m);
    mk_hdr[HDR_ADDR_HI:HDR_ADDR_LO] = a;
  endfunction

  task automatic send(
    input msg_type_t            m,
    input logic [TILE_ID_W-1:0] dst,
    input logic [LADDR_W-1:0]   la,
    input logic                 we,
    input logic                 excl
  );
    if (iss_n == 2'd0) begin
      iss0_msg = m; iss0_dst = dst; iss0_laddr = la;
      iss0_we = we; iss0_excl = excl;
      iss_n = 2'd1;
    end else begin
      iss1_msg = m; iss1_dst = dst; iss1_laddr = la;
      iss1_we = we; iss1_excl = excl;
      iss_n = 2'd2;
    end
  endtask

  function automatic logic [TILE_ID_W-1:0] low_tile(input logic [TILE_COUNT-1:0] m);
    logic found;
    begin
      found    = 1'b0;
      low_tile = '0;
      for (int i = 0; i < TILE_COUNT; i++) begin
        if (!found && m[i]) begin
          found    = 1'b1;
          low_tile = TILE_ID_W'(i);
        end
      end
    end
  endfunction

  function automatic logic [DIR_USED_W-1:0] pack_entry(
    input dir_state_t            st,
    input logic [TILE_ID_W-1:0]  ow,
    input logic [TILE_COUNT-1:0] sh,
    input logic                  v
  );
    pack_entry = '0;
    pack_entry[2:0]                       = st;
    pack_entry[3 +: TILE_ID_W]            = ow;
    pack_entry[3+TILE_ID_W +: TILE_COUNT] = sh;
    pack_entry[DIR_VALID_BIT]             = v;
  endfunction

  function automatic dir_state_t decode_dir_state(input logic [2:0] raw);
    case (raw)
      3'b000:  decode_dir_state = DIR_I;
      3'b001:  decode_dir_state = DIR_S;
      3'b010:  decode_dir_state = DIR_E;
      3'b011:  decode_dir_state = DIR_M;
      3'b100:  decode_dir_state = DIR_MEM_WAIT;
      3'b101:  decode_dir_state = DIR_FWD_WAIT;
      3'b110:  decode_dir_state = DIR_INV_WAIT;
      default: decode_dir_state = DIR_EVICT;
    endcase
  endfunction

  function automatic logic line_scoped(input msg_type_t m);
    case (m)
      MSG_GETS, MSG_GETM, MSG_PUTS, MSG_PUTM, MSG_DMA_WRITE: line_scoped = 1'b1;
      default: line_scoped = 1'b0;
    endcase
  endfunction

  // Precomputed shared address / bitmask wires
  wire [LADDR_W-1:0]    dline_laddr        = dline[ADDR_W-1:OFFSET_W];
  wire [LADDR_W-1:0]    v_laddr            = v_addr[ADDR_W-1:OFFSET_W];
  wire                  h_eq_dline         = (h_laddr == dline_laddr);
  wire                  h_eq_vaddr         = (h_laddr == v_laddr);
  wire                  h_src_eq_req       = (h_src == req_tile);
  wire                  h_src_eq_owner     = (h_src == owner);
  wire                  h_src_eq_vowner    = (h_src == v_owner);
  wire [TILE_COUNT-1:0] h_src_bit          = TILE_COUNT'(1) << h_src;
  wire [TILE_COUNT-1:0] req_tile_bit       = TILE_COUNT'(1) << req_tile;
  wire [TILE_COUNT-1:0] owner_bit          = TILE_COUNT'(1) << owner;
  wire [TILE_ID_W-1:0]  inv_low_t          = low_tile(inv_mask);
  wire [TILE_COUNT-1:0] inv_low_bit        = TILE_COUNT'(1) << inv_low_t;
  wire [TILE_COUNT-1:0] inv_pop_lsb        = inv_mask & (inv_mask - TILE_COUNT'(1));
  wire [TILE_COUNT-1:0] sharers_clr_hsrc   = sharers & ~h_src_bit;
  wire [TILE_COUNT-1:0] v_sharers_clr_hsrc = v_sharers & ~h_src_bit;
  wire [TILE_COUNT-1:0] dup_clr_hsrc       = dup_mask & ~h_src_bit;

  function automatic logic unblock_is_stale(
    input logic [TILE_ID_W-1:0] src,
    input logic [LADDR_W-1:0]   laddr
  );
    unblock_is_stale = (laddr != dline_laddr) || (src != req_tile) ||
      !(((state == DIR_MEM_WAIT) && (phase == 2'd2)) ||
        ((state == DIR_INV_WAIT) && data_sent) ||
        ((state == DIR_FWD_WAIT) && data_sent));
  endfunction

  // Fast 4-way set-associative lookup in set h_set (Tree-PLRU eviction)
  logic             lookup_hit;
  logic [4:0]       lookup_idx;
  logic             free_hit;
  logic [4:0]       free_idx;
  logic [WAY_W-1:0] lru_way;
  logic [4:0]       lru_idx;

  wire [SET_W-1:0] h_set = h_laddr[L2_SET_HI-OFFSET_W : L2_SET_LO-OFFSET_W];
  wire [TAG_W-1:0] h_tag = tag_of(h_laddr[LADDR_W-1 : L2_SET_HI+1-OFFSET_W],
                                  h_laddr[L1_SET_HI-OFFSET_W : L1_SET_LO-OFFSET_W]);

  // 4 per-way 8x34 Distributed LUTRAMs (single write per cycle, 1 lookup read + 1 probe read)
  wire [TAG_W-1:0]       meta_wr_tag   = sw_load
    ? tag_of(sw_laddr[LADDR_W-1 : L2_SET_HI+1-OFFSET_W], sw_laddr[L1_SET_HI-OFFSET_W : L1_SET_LO-OFFSET_W])
    : tag_of(dline_d[ADDR_W-1 : L2_SET_HI+1], dline_d[L1_SET_HI : L1_SET_LO]);
  wire                   meta_wr_active = !sw_load && (state_d != DIR_I || valid_d);
  wire                   meta_wr_en     = sw_load ? !sw_found : 1'b1;
  wire [SET_W-1:0]       meta_wr_set    = sw_load ? sw_idx[4:2] : cur_set_d;
  wire [WAY_W-1:0]       meta_wr_way    = sw_load ? sw_idx[1:0] : cur_way_d;
  wire [DIR_META_W-1:0]  meta_wr_data   = meta_wr_active
    ? {line_dirty_d, meta_wr_tag, pack_entry(state_d, owner_d, sharers_d, valid_d)}
    : {1'b0, meta_wr_tag, {DIR_USED_W{1'b0}}};

  generate
    for (genvar gw = 0; gw < DIR_WAYS; gw++) begin : g_dir_meta
      (* ram_style = "distributed" *)
      logic [DIR_META_W-1:0] way_meta_ram [0:DIR_SETS-1];
      always_ff @(posedge clk) begin
        if (meta_wr_en && (meta_wr_way == WAY_W'(gw)))
          way_meta_ram[meta_wr_set] <= meta_wr_data;
      end
      assign way_meta_rd[gw]   = way_meta_ram[h_set];
      assign probe_meta_rd[gw] = PROBE_EN ? way_meta_ram[dir_probe_idx[4:2]] : '0;
    end
  endgenerate

  always_comb begin
    lookup_hit = 1'b0;
    lookup_idx = {h_set, 2'd0};
    free_hit   = 1'b0;
    free_idx   = {h_set, 2'd0};
    for (int w = 0; w < DIR_WAYS; w++) begin
      if (!lookup_hit && ent_busy[h_set][w] &&
          (way_meta_rd[w][DIR_USED_W +: TAG_W] == h_tag)) begin
        lookup_hit = 1'b1;
        lookup_idx = {h_set, WAY_W'(w)};
      end
      if (!free_hit && !ent_busy[h_set][w]) begin
        free_hit = 1'b1;
        free_idx = {h_set, WAY_W'(w)};
      end
    end
    lru_way = plru_vic(ent_plru[h_set]);
    lru_idx = {h_set, lru_way};
  end

  // Per-VC RX priority: RESP > INV > FWD > REQ
  wire [3:0]           h_rx_slot     = {h_vc, rxq_rd[h_vc]};
  wire [RX_META_W-1:0] h_meta_raw    = rxq_meta_ram[h_rx_slot];
  wire                 rx_item_ready = !rxq_empty &&
                                       ((msg_to_len(h_msg) == 6'd1) ||
                                        (rx_bram_vld_q && (rx_bram_slot_q == h_rx_slot)));

  always_comb begin
    rxq_empty = 1'b1;
    h_vc      = VC_REQ;
    if      (rxq_cnt[VC_RESP] != 3'd0) begin rxq_empty = 1'b0; h_vc = VC_RESP; end
    else if (rxq_cnt[VC_INV]  != 3'd0) begin rxq_empty = 1'b0; h_vc = VC_INV;  end
    else if (rxq_cnt[VC_FWD]  != 3'd0) begin rxq_empty = 1'b0; h_vc = VC_FWD;  end
    else if (rxq_cnt[VC_REQ]  != 3'd0) begin rxq_empty = 1'b0; h_vc = VC_REQ;  end

    h_msg   = rxq_empty ? MSG_RSVD0 : decode_msg(h_meta_raw[RX_META_W-1 -: 4]);
    h_src   = h_meta_raw[LADDR_W+1 +: TILE_ID_W];
    h_we    = h_meta_raw[LADDR_W];
    h_laddr = h_meta_raw[LADDR_W-1:0];
    h_addr  = {h_laddr, {OFFSET_W{1'b0}}};
    h_data  = rx_bram_rd_q;
  end

  logic pop;
  logic invack_unsol, invack_unmatch;

  // Main directory FSM
  always_comb begin
    logic                  do_bank_rd, do_bank_wr, do_bank_wr_dirty;
    logic [DIR_META_W-1:0] vic_meta;
    logic [DIR_USED_W-1:0] vic_word;
    logic [TAG_W-1:0]      vic_tag;
    logic                  vic_dirty;

    vic_meta             = '0;
    vic_word             = '0;
    vic_tag              = '0;
    vic_dirty            = 1'b0;
    state_d              = state;
    valid_d              = valid;
    dline_d              = dline;
    owner_d              = owner;
    sharers_d            = sharers;
    pending_op_d         = pending_op;
    req_tile_d           = req_tile;
    phase_d              = phase;
    inv_mask_d           = inv_mask;
    inv_sent_mask_d      = inv_sent_mask;
    dup_mask_d           = dup_mask;
    data_sent_d          = data_sent;
    serving_d            = serving;
    cur_idx_d            = cur_idx;
    sw_load_d            = 1'b0;
    sw_laddr_d           = sw_laddr;
    sw_idx_d             = sw_idx;
    sw_found_d           = sw_found;
    touch                = 1'b0;
    touch_idx            = cur_idx;
    evict_sub_d          = evict_sub;
    v_addr_d             = v_addr;
    v_owner_d            = v_owner;
    v_sharers_d          = v_sharers;
    v_dirty_d            = v_dirty;
    v_inv_sent_d         = v_inv_sent;
    line_dirty_d         = line_dirty;
    dfw_guard_valid_d    = dfw_guard_valid;
    dfw_guard_laddr_d    = dfw_guard_laddr;
    dfw_guard_src_mask_d = dfw_guard_src_mask;
    dfw_dup              = 1'b0;
    invack_unsol         = 1'b0;
    invack_unmatch       = 1'b0;
    pop                  = 1'b0;
    bank_rsp_used        = 1'b0;

    iss0_msg  = MSG_RSVD0; iss0_dst  = '0; iss0_laddr = '0; iss0_we = 1'b0; iss0_excl = 1'b0;
    iss1_msg  = MSG_RSVD0; iss1_dst  = '0; iss1_laddr = '0; iss1_we = 1'b0; iss1_excl = 1'b0;
    iss_data_is_bank = 1'b0;
    iss_n     = 2'd0;

    do_bank_rd       = 1'b0;
    do_bank_wr       = 1'b0;
    do_bank_wr_dirty = 1'b0;

    if (serving) begin
      if (phase == 2'd0) begin
        do_bank_rd = 1'b1;
        phase_d    = 2'd1;
      end else if (bank_rsp_rd) begin
        bank_rsp_used = 1'b1;
        send(MSG_DATA, req_tile, dline_laddr, 1'b0, (pending_op == POP_GETM));
        iss_data_is_bank = 1'b1;
        if (state == DIR_S) sharers_d = sharers | req_tile_bit;
        phase_d   = 2'd0;
        serving_d = 1'b0;
      end
    end else if (state == DIR_EVICT) begin
      case (evict_sub)
        EVICT_INV_SHARERS: begin
          if (v_sharers == '0 && inv_mask == '0) begin
            if (v_dirty) begin
              evict_sub_d = EVICT_WRITE_BACK;
              phase_d     = 2'd0;
            end else begin
              valid_d      = 1'b0;
              line_dirty_d = 1'b0;
              state_d      = DIR_MEM_WAIT;
              phase_d      = 2'd0;
              evict_sub_d  = EVICT_NONE;
            end
          end else begin
            if (inv_mask != '0) begin
              send(MSG_INV, inv_low_t, v_laddr, 1'b0, 1'b0);
              inv_mask_d = inv_pop_lsb;
            end
            if (rx_item_ready) begin
              if (h_eq_vaddr && h_msg == MSG_INVACK) begin
                pop         = 1'b1;
                v_sharers_d = v_sharers_clr_hsrc;
              end else if (h_eq_vaddr && h_msg == MSG_PUTS) begin
                pop         = 1'b1;
                v_sharers_d = v_sharers_clr_hsrc;
                inv_mask_d  = ((inv_mask != '0) ? inv_pop_lsb : inv_mask) & ~h_src_bit;
                send(MSG_PUTACK, h_src, v_laddr, 1'b0, 1'b0);
              end else if (h_eq_vaddr && h_msg == MSG_PUTM) begin
                pop              = 1'b1;
                do_bank_wr       = 1'b1;
                do_bank_wr_dirty = 1'b1;
                v_dirty_d        = 1'b1;
                line_dirty_d     = 1'b1;
                v_sharers_d      = v_sharers_clr_hsrc;
                inv_mask_d       = ((inv_mask != '0) ? inv_pop_lsb : inv_mask) & ~h_src_bit;
                send(MSG_PUTACK, h_src, v_laddr, 1'b0, 1'b0);
              end else if (!h_eq_vaddr && h_msg == MSG_INVACK) begin
                pop = 1'b1;
                if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
              end
            end
          end
        end

        EVICT_RECALL_OWNER: begin
          if (!v_inv_sent) begin
            send(MSG_INV, v_owner, v_laddr, 1'b0, 1'b0);
            v_inv_sent_d = 1'b1;
          end else if (rx_item_ready) begin
            if (h_eq_vaddr && h_src_eq_vowner && h_msg == MSG_PUTM) begin
              pop              = 1'b1;
              do_bank_wr       = 1'b1;
              do_bank_wr_dirty = 1'b1;
              v_dirty_d        = 1'b1;
              line_dirty_d     = 1'b1;
              send(MSG_PUTACK, v_owner, v_laddr, 1'b0, 1'b0);
            end else if (h_eq_vaddr && h_src_eq_vowner && h_msg == MSG_PUTS) begin
              pop = 1'b1;
              send(MSG_PUTACK, v_owner, v_laddr, 1'b0, 1'b0);
            end else if (h_eq_vaddr && h_src_eq_vowner && h_msg == MSG_INVACK) begin
              pop = 1'b1;
              if (v_dirty) begin
                evict_sub_d = EVICT_WRITE_BACK;
                phase_d     = 2'd0;
              end else begin
                valid_d      = 1'b0;
                line_dirty_d = 1'b0;
                state_d      = DIR_MEM_WAIT;
                phase_d      = 2'd0;
                evict_sub_d  = EVICT_NONE;
              end
            end else if (h_msg == MSG_INVACK && (!h_eq_vaddr || !h_src_eq_vowner)) begin
              pop = 1'b1;
              if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
            end
          end
        end

        EVICT_WRITE_BACK: begin
          if (phase == 2'd0) begin
            do_bank_rd = 1'b1;
            phase_d    = 2'd1;
          end else if (bank_rsp_rd) begin
            bank_rsp_used = 1'b1;
            valid_d      = 1'b0;
            line_dirty_d = 1'b0;
            state_d      = DIR_MEM_WAIT;
            phase_d      = 2'd0;
            evict_sub_d  = EVICT_NONE;
          end
        end

        default: begin
          valid_d      = 1'b0;
          line_dirty_d = 1'b0;
          state_d      = DIR_MEM_WAIT;
          phase_d      = 2'd0;
        end
      endcase
    end else if (state == DIR_MEM_WAIT) begin
      if (phase == 2'd0) begin
        do_bank_rd = 1'b1;
        phase_d    = 2'd1;
      end else if (phase == 2'd1 && bank_rsp_rd) begin
        bank_rsp_used = 1'b1;
        send(MSG_DATA, req_tile, dline_laddr, 1'b0, 1'b1);
        iss_data_is_bank = 1'b1;
        valid_d     = 1'b1;
        phase_d     = 2'd2;
        data_sent_d = 1'b1;
      end else if (phase == 2'd2 && rx_item_ready &&
                   h_msg == MSG_UNBLOCK && h_src_eq_req && h_eq_dline) begin
        pop          = 1'b1;
        owner_d      = req_tile;
        sharers_d    = req_tile_bit;
        pending_op_d = POP_NONE;
        state_d      = (pending_op == POP_GETM) ? DIR_M : DIR_E;
        phase_d      = 2'd0;
        data_sent_d  = 1'b0;
      end else if (rx_item_ready && h_msg == MSG_INVACK) begin
        pop = 1'b1;
        if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
      end
    end else if (state == DIR_INV_WAIT) begin
      if (inv_mask != '0) begin
        send(MSG_INV, inv_low_t, dline_laddr, 1'b0, 1'b0);
        inv_sent_mask_d = inv_sent_mask | inv_low_bit;
        inv_mask_d = inv_pop_lsb;
      end
      if (rx_item_ready && h_eq_dline) begin
        if (h_msg == MSG_INVACK) begin
          pop = 1'b1;
          if (dup_mask[h_src]) begin
            // duplicate INVACK from the PUTS/PUTM race: never counts
            dup_mask_d = dup_clr_hsrc;
          end else if (inv_sent_mask[h_src]) begin
            sharers_d       = sharers_clr_hsrc;
            inv_sent_mask_d = inv_sent_mask_d & ~h_src_bit;
          end else begin
            invack_unsol = 1'b1;
          end
        end else if (h_msg == MSG_PUTS) begin
          // Concurrent replacement eviction: the L1 that sent PUTS from E is
          // waiting for PUTACK before re-issuing its deferred miss.
          pop       = 1'b1;
          sharers_d = sharers_clr_hsrc;
          if (inv_sent_mask_d[h_src]) begin
            dup_mask_d      = dup_mask | h_src_bit;
            inv_sent_mask_d = inv_sent_mask_d & ~h_src_bit;
          end
          send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
        end else if (h_msg == MSG_PUTM) begin
          pop               = 1'b1;
          sharers_d         = sharers_clr_hsrc;
          if (inv_sent_mask_d[h_src]) begin
            dup_mask_d      = dup_mask | h_src_bit;
            inv_sent_mask_d = inv_sent_mask_d & ~h_src_bit;
          end
          do_bank_wr       = 1'b1;
          do_bank_wr_dirty = 1'b1;
          line_dirty_d     = 1'b1;
          send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
        end else if (h_msg == MSG_UNBLOCK && h_src_eq_req && data_sent) begin
          pop          = 1'b1;
          owner_d      = req_tile;
          sharers_d    = req_tile_bit;
          pending_op_d = POP_NONE;
          state_d      = DIR_M;
          data_sent_d  = 1'b0;
        end
      end else if (rx_item_ready && !h_eq_dline && h_msg == MSG_INVACK) begin
        pop = 1'b1;
        if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
      end
      if (sharers == '0 && inv_mask == '0 && !data_sent && !(pop && h_msg == MSG_PUTM)) begin
        if (phase == 2'd0) begin
          do_bank_rd = 1'b1;
          phase_d    = 2'd1;
        end else if (bank_rsp_rd) begin
          bank_rsp_used = 1'b1;
          send(MSG_DATA, req_tile, dline_laddr, 1'b0, 1'b1);
          iss_data_is_bank = 1'b1;
          data_sent_d = 1'b1;
          phase_d     = 2'd0;
        end
      end
    end else if (state == DIR_FWD_WAIT) begin
      if (phase == 2'd1 && bank_rsp_rd && !data_sent) begin
        bank_rsp_used = 1'b1;
        send(MSG_DATA, req_tile, dline_laddr, 1'b0, (pending_op == POP_GETM));
        iss_data_is_bank = 1'b1;
        data_sent_d = 1'b1;
        phase_d     = 2'd0;
      end
      if (rx_item_ready && h_eq_dline) begin
        if (h_msg == MSG_DATAFWD) begin
          pop = 1'b1;
          if (dfw_guard_valid && dfw_guard_laddr == h_laddr && dfw_guard_src_mask[h_src]) begin
            dfw_dup = 1'b1;
          end else begin
            do_bank_wr       = 1'b1;
            do_bank_wr_dirty = h_we;
            valid_d          = 1'b1;
            line_dirty_d     = h_we;
            if (!data_sent) begin
              send(MSG_DATA, req_tile, dline_laddr, 1'b0, (pending_op == POP_GETM));
              data_sent_d = 1'b1;
            end
            dfw_guard_valid_d    = 1'b1;
            dfw_guard_laddr_d    = h_laddr;
            dfw_guard_src_mask_d = (dfw_guard_valid && dfw_guard_laddr != h_laddr)
                                     ? dfw_src_bit
                                     : (dfw_guard_src_mask | dfw_src_bit);
          end
        end else if (h_msg == MSG_PUTM) begin
          pop              = 1'b1;
          do_bank_wr       = 1'b1;
          do_bank_wr_dirty = 1'b1;
          valid_d          = 1'b1;
          line_dirty_d     = 1'b1;
          sharers_d        = sharers_clr_hsrc;
          send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
          if (!data_sent) begin
            send(MSG_DATA, req_tile, dline_laddr, 1'b0, (pending_op == POP_GETM));
            data_sent_d = 1'b1;
          end
        end else if (h_msg == MSG_PUTS) begin
          pop       = 1'b1;
          sharers_d = sharers_clr_hsrc;
          send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
          if (!data_sent && phase == 2'd0) begin
            do_bank_rd = 1'b1;
            phase_d    = 2'd1;
          end
        end else if (h_msg == MSG_INVACK) begin
          pop       = 1'b1;
          sharers_d = sharers_clr_hsrc;
          if (!data_sent && phase == 2'd0) begin
            do_bank_rd = 1'b1;
            phase_d    = 2'd1;
          end
        end else if (h_msg == MSG_UNBLOCK && h_src_eq_req && data_sent) begin
          pop                  = 1'b1;
          dfw_guard_valid_d    = 1'b0;
          dfw_guard_src_mask_d = '0;
          if (pending_op == POP_GETM) begin
            owner_d   = req_tile;
            sharers_d = req_tile_bit;
            state_d   = DIR_M;
          end else begin
            owner_d   = '0;
            sharers_d = sharers | req_tile_bit;
            state_d   = DIR_S;
          end
          pending_op_d = POP_NONE;
          phase_d      = 2'd0;
          data_sent_d  = 1'b0;
        end
      end else if (rx_item_ready && !h_eq_dline && h_msg == MSG_INVACK) begin
        pop = 1'b1;
        if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
      end
    end else if (rx_item_ready && !sw_load) begin
      // Stable states (DIR_I, DIR_S, DIR_E, DIR_M)
      if (line_scoped(h_msg) && !h_eq_dline) begin
        if (!lookup_hit && !free_hit) begin
          if (h_msg == MSG_GETS || h_msg == MSG_GETM) begin : b_lru_evict
            vic_meta  = way_meta_rd[lru_way];
            vic_word  = vic_meta[DIR_USED_W-1:0];
            vic_tag   = vic_meta[DIR_USED_W +: TAG_W];
            vic_dirty = vic_meta[DIR_META_W-1];
            pop          = 1'b1;
            v_addr_d     = addr_of(vic_tag, h_set);
            v_owner_d    = vic_word[3 +: TILE_ID_W];
            v_sharers_d  = vic_word[3+TILE_ID_W +: TILE_COUNT];
            v_dirty_d    = vic_dirty;
            v_inv_sent_d = 1'b0;
            inv_mask_d   = '0;
            owner_d      = vic_word[3 +: TILE_ID_W];
            sharers_d    = vic_word[3+TILE_ID_W +: TILE_COUNT];
            valid_d      = vic_word[DIR_VALID_BIT];
            line_dirty_d = vic_dirty;
            dline_d      = h_addr;
            req_tile_d   = h_src;
            pending_op_d = (h_msg == MSG_GETM) ? POP_GETM : POP_GETS;
            phase_d      = 2'd0;
            data_sent_d  = 1'b0;
            state_d      = DIR_EVICT;
            cur_idx_d    = lru_idx;
            touch        = 1'b1;
            touch_idx    = lru_idx;
            if (vic_word[2:0] == DIR_E || vic_word[2:0] == DIR_M) begin
              evict_sub_d = EVICT_RECALL_OWNER;
            end else if (vic_word[2:0] == DIR_S &&
                         vic_word[3+TILE_ID_W +: TILE_COUNT] != '0) begin
              evict_sub_d = EVICT_INV_SHARERS;
              inv_mask_d  = vic_word[3+TILE_ID_W +: TILE_COUNT];
            end else if (vic_dirty) begin
              evict_sub_d = EVICT_WRITE_BACK;
            end else begin
              evict_sub_d = EVICT_NONE;
            end
          end else begin
            // Stale PUTS/PUTM for an evicted/untracked line when set is full
            pop = 1'b1;
            if (h_msg == MSG_PUTM)
              send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
          end
        end else begin
          sw_load_d  = 1'b1;
          sw_laddr_d = h_laddr;
          sw_idx_d   = lookup_hit ? lookup_idx : free_idx;
          sw_found_d = lookup_hit;
        end
      end else begin
        case (state)
          DIR_I: begin
            pop = 1'b1;
            if (h_msg == MSG_GETS || h_msg == MSG_GETM) begin
              touch        = 1'b1;
              dline_d      = h_addr;
              req_tile_d   = h_src;
              pending_op_d = (h_msg == MSG_GETM) ? POP_GETM : POP_GETS;
              state_d      = DIR_MEM_WAIT;
              phase_d      = 2'd0;
              data_sent_d  = 1'b0;
            end else if (h_msg == MSG_PUTM) begin
              do_bank_wr       = 1'b1;
              do_bank_wr_dirty = 1'b1;
              valid_d          = 1'b1;
              line_dirty_d     = 1'b1;
              dline_d          = h_addr;
              send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
            end else if (h_msg == MSG_INVACK) begin
              if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
            end
          end

          DIR_S: begin
            pop = 1'b1;
            if (h_msg == MSG_GETS) begin
              touch        = 1'b1;
              req_tile_d   = h_src;
              pending_op_d = POP_GETS;
              serving_d    = 1'b1;
              phase_d      = 2'd0;
            end else if (h_msg == MSG_GETM) begin
              pending_op_d    = POP_GETM;
              req_tile_d      = h_src;
              owner_d         = '0;
              sharers_d       = sharers_clr_hsrc;
              inv_mask_d      = sharers_clr_hsrc;
              inv_sent_mask_d = '0;
              state_d         = DIR_INV_WAIT;
              phase_d         = 2'd0;
              data_sent_d     = 1'b0;
            end else if (h_msg == MSG_PUTS) begin
              sharers_d = sharers_clr_hsrc;
              if (sharers_clr_hsrc == '0) state_d = DIR_I;
            end else if (h_msg == MSG_INVACK) begin
              if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
            end
          end

          DIR_E: begin
            if (h_msg == MSG_GETS || h_msg == MSG_GETM) begin
              pop   = 1'b1;
              touch = 1'b1;
              if (h_src_eq_owner) begin
                req_tile_d   = h_src;
                pending_op_d = (h_msg == MSG_GETM) ? POP_GETM : POP_GETS;
                serving_d    = 1'b1;
                phase_d      = 2'd0;
              end else begin
                pending_op_d = (h_msg == MSG_GETM) ? POP_GETM : POP_GETS;
                req_tile_d   = h_src;
                sharers_d    = owner_bit | h_src_bit;
                state_d      = DIR_FWD_WAIT;
                phase_d      = 2'd0;
                data_sent_d  = 1'b0;
                send((h_msg == MSG_GETS) ? MSG_FWD_GETS : MSG_FWD_GETM, owner, dline_laddr, 1'b0, 1'b0);
              end
            end else if (h_msg == MSG_PUTS) begin
              pop = 1'b1;
              if (h_src_eq_owner) begin
                owner_d   = '0;
                sharers_d = '0;
                send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
                state_d   = DIR_I;
              end else begin
                sharers_d = sharers_clr_hsrc;
              end
            end else if (h_msg == MSG_PUTM) begin
              pop = 1'b1;
              if (h_src_eq_owner) begin
                do_bank_wr       = 1'b1;
                do_bank_wr_dirty = 1'b1;
                owner_d          = '0;
                sharers_d        = '0;
                send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
                state_d          = DIR_I;
                line_dirty_d     = 1'b1;
              end else begin
                send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
              end
            end else begin
              pop = 1'b1; // never block the VC queue
              if (h_msg == MSG_INVACK) begin
                if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
                else invack_unmatch = 1'b1;
              end
            end
          end

          DIR_M: begin
            if (h_msg == MSG_GETS || h_msg == MSG_GETM) begin
              pop   = 1'b1;
              touch = 1'b1;
              // Bank is stale in DIR_M: always forward to the owner (bank stays authoritative only in DIR_E).
              req_tile_d   = h_src;
              pending_op_d = (h_msg == MSG_GETM) ? POP_GETM : POP_GETS;
              if (!h_src_eq_owner)
                sharers_d = owner_bit | h_src_bit;
              state_d      = DIR_FWD_WAIT;
              phase_d      = 2'd0;
              data_sent_d  = 1'b0;
              send((h_msg == MSG_GETS) ? MSG_FWD_GETS : MSG_FWD_GETM, owner, dline_laddr, 1'b0, 1'b0);
            end else if (h_msg == MSG_PUTM) begin
              pop = 1'b1;
              if (h_src_eq_owner) begin
                do_bank_wr       = 1'b1;
                do_bank_wr_dirty = 1'b1;
                owner_d          = '0;
                sharers_d        = '0;
                send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
                state_d          = DIR_I;
                line_dirty_d     = 1'b1;
              end else begin
                send(MSG_PUTACK, h_src, h_laddr, 1'b0, 1'b0);
              end
            end else if (h_msg == MSG_PUTS) begin
              pop = 1'b1;
            end else begin
              pop = 1'b1; // never block the VC queue
              if (h_msg == MSG_INVACK) begin
                if (dup_mask[h_src]) dup_mask_d = dup_clr_hsrc;
                else invack_unmatch = 1'b1;
              end
            end
          end

          default: pop = 1'b1;
        endcase
      end
    end
    // If the cycle's messages do not fit in the TX queue, nothing commits and
    // the FSM retries next cycle (no message is ever dropped).
    // Same condition as tx_push_ok, written inline so this block never reads
    // tx_push_ok (which depends on iss_n): that was the UNOPTFLAT loop.
    if ((iss_n != 2'd0) && !({1'b0,iss_n} <= tx_free)) begin
      // No side effect may happen in a retried cycle.
      pop                  = 1'b0;
      do_bank_rd           = 1'b0;
      do_bank_wr           = 1'b0;
      dfw_dup              = 1'b0;
      invack_unsol         = 1'b0;
      invack_unmatch       = 1'b0;
      state_d              = state;
      valid_d              = valid;
      dline_d              = dline;
      owner_d              = owner;
      sharers_d            = sharers;
      pending_op_d         = pending_op;
      req_tile_d           = req_tile;
      phase_d              = phase;
      inv_mask_d           = inv_mask;
      inv_sent_mask_d      = inv_sent_mask;
      dup_mask_d           = dup_mask;
      data_sent_d          = data_sent;
      serving_d            = serving;
      evict_sub_d          = evict_sub;
      v_addr_d             = v_addr;
      v_owner_d            = v_owner;
      v_sharers_d          = v_sharers;
      v_dirty_d            = v_dirty;
      v_inv_sent_d         = v_inv_sent;
      line_dirty_d         = line_dirty;
      cur_idx_d            = cur_idx;
      sw_load_d            = sw_load;
      sw_laddr_d           = sw_laddr;
      sw_idx_d             = sw_idx;
      sw_found_d           = sw_found;
      dfw_guard_valid_d    = dfw_guard_valid;
      dfw_guard_laddr_d    = dfw_guard_laddr;
      dfw_guard_src_mask_d = dfw_guard_src_mask;
    end

    bank_req_valid    = do_bank_wr || do_bank_rd;
    bank_req_is_write = do_bank_wr;
    bank_req_dirty    = do_bank_wr && do_bank_wr_dirty;
    bank_req_addr     = do_bank_wr ? h_addr : ((!serving && (state == DIR_EVICT)) ? v_addr : dline);
    bank_req_wdata    = h_data;
    bank_req_wstrb    = do_bank_wr ? {LINE_BITS/8{1'b1}} : '0;
    bank_req_source   = SRC_REMOTE;
  end


  // Single-write-port control for txq_data
  wire iss0_has_data = (msg_to_len(iss0_msg) > 6'd1);
  wire iss1_has_data = (iss_n == 2'd2) && (msg_to_len(iss1_msg) > 6'd1);
  wire tx_data_we    = tx_push_ok && (iss0_has_data || iss1_has_data);
  wire [$clog2(TX_DEPTH)-1:0] tx_data_waddr = iss1_has_data ? (tx_wr + 2'd1) : tx_wr;
  wire [LINE_BITS-1:0]        tx_data_wdata = iss_data_is_bank ? bank_rsp_rdata : h_data;

  // Single-write-port per-lane BRAM control (eliminates 448b rx_data shift reg) & rxq_meta_ram (LUTRAM)
  wire       rx_beat_we    = noc_req_valid && rx_active;
  wire [2:0] rx_beat_lane  = rx_flt[2:0] - 3'd1;
  wire       rx_data_we    = rx_beat_we && (rx_flt == 4'd8);
  wire [3:0] rx_data_waddr = {rx_push_vc, rxq_wr[rx_push_vc]};
  wire [RX_META_W-1:0] rx_meta_wdata = rx_active
    ? {rx_hdr_msg, rx_hdr_src, rx_hdr_we, rx_hdr_laddr}
    : {decode_msg(noc_req_flit[HDR_MSG_HI:HDR_MSG_LO]),
       noc_req_flit[HDR_SRC_LO +: TILE_ID_W],
       noc_req_flit[HDR_WE],
       noc_req_flit[HDR_ADDR_HI : HDR_ADDR_LO + OFFSET_W]};

  generate
    for (genvar gl = 0; gl < 8; gl++) begin : g_rx_lane
      (* ram_style = "block" *)
      logic [63:0] lane_ram [0:(4*RXQ_DEPTH)-1];
      always_ff @(posedge clk) begin
        if (rx_beat_we && (rx_beat_lane == 3'(gl)))
          lane_ram[rx_data_waddr] <= noc_req_flit[63:0];
        rx_bram_rd_q[gl*64 +: 64] <= lane_ram[h_rx_slot];
      end
    end
  endgenerate

  // Unreset Distributed LUTRAM (txq_data, rxq_meta_ram)
  always_ff @(posedge clk) begin
    if (tx_data_we)
      txq_data[tx_data_waddr] <= tx_data_wdata;
    if (rx_publish)
      rxq_meta_ram[rx_data_waddr] <= rx_meta_wdata;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state      <= DIR_I;
      valid      <= 1'b0;
      dline      <= '0;
      owner      <= '0;
      sharers    <= '0;
      pending_op <= POP_NONE;
      req_tile   <= '0;
      phase      <= 2'd0;
      inv_mask   <= '0;
      inv_sent_mask <= '0;
      dup_mask      <= '0;
      data_sent  <= 1'b0;
      serving    <= 1'b0;
      evict_sub  <= EVICT_NONE;
      v_addr     <= '0;
      v_owner    <= '0;
      v_sharers  <= '0;
      v_dirty    <= 1'b0;
      v_inv_sent <= 1'b0;
      line_dirty <= 1'b0;
      cur_idx    <= 5'd0;
      sw_load    <= 1'b0;
      sw_laddr   <= '0;
      sw_idx     <= 5'd0;
      sw_found   <= 1'b0;
      sw_meta_q  <= '0;
      dfw_guard_valid    <= 1'b0;
      dfw_guard_laddr    <= '0;
      dfw_guard_src_mask <= '0;
      rx_bram_vld_q      <= 1'b0;
      rx_bram_slot_q     <= 4'd0;
      bank_pending <= '0;
      tx_wr <= '0; tx_rd <= '0; tx_cnt <= '0;
      tx_busy <= 1'b0; tx_flt <= '0; tx_len <= '0;
      tx_cur_msg <= MSG_RSVD0; tx_cur_dst <= '0; tx_cur_laddr <= '0;
      tx_cur_we <= 1'b0; tx_cur_excl <= 1'b0;
      for (int vc = 0; vc < 4; vc++) begin
        rxq_wr[vc] <= '0; rxq_rd[vc] <= '0; rxq_cnt[vc] <= '0;
      end
      rx_active <= 1'b0; rx_flt <= '0;
      rx_hdr_msg <= MSG_RSVD0; rx_hdr_src <= '0; rx_hdr_laddr <= '0;
      rx_hdr_we <= 1'b0; rx_hdr_excl <= 1'b0;
      rx_oflow_o <= 1'b0; tx_oflow_o <= 1'b0;
      for (int s = 0; s < DIR_SETS; s++) begin
        ent_plru[s] <= '0;
        for (int w = 0; w < DIR_WAYS; w++) begin
          ent_busy[s][w] <= 1'b0;
        end
      end
      for (int i = 0; i < TX_DEPTH; i++) begin
        txq_msg[i]   <= MSG_RSVD0;
        txq_dst[i]   <= '0;
        txq_laddr[i] <= '0;
        txq_we[i]    <= 1'b0;
        txq_excl[i]  <= 1'b0;
      end
    end else begin
      state      <= state_d;
      valid      <= valid_d;
      dline      <= dline_d;
      owner      <= owner_d;
      sharers    <= sharers_d;
      pending_op <= pending_op_d;
      req_tile   <= req_tile_d;
      phase      <= phase_d;
      inv_mask   <= inv_mask_d;
      inv_sent_mask <= inv_sent_mask_d;
      dup_mask      <= dup_mask_d;
      data_sent  <= data_sent_d;
      serving    <= serving_d;
      evict_sub  <= evict_sub_d;
      v_addr     <= v_addr_d;
      v_owner    <= v_owner_d;
      v_sharers  <= v_sharers_d;
      v_dirty    <= v_dirty_d;
      v_inv_sent <= v_inv_sent_d;
      line_dirty <= line_dirty_d;
      cur_idx    <= cur_idx_d;
      sw_load    <= sw_load_d;
      sw_laddr   <= sw_laddr_d;
      sw_idx     <= sw_idx_d;
      sw_found   <= sw_found_d;
      if (sw_load_d) sw_meta_q <= way_meta_rd[sw_idx_d[1:0]];
      dfw_guard_valid    <= dfw_guard_valid_d;
      dfw_guard_laddr    <= dfw_guard_laddr_d;
      dfw_guard_src_mask <= dfw_guard_src_mask_d;

      rx_bram_slot_q <= h_rx_slot;
      rx_bram_vld_q  <= !rxq_empty && !pop && !(rx_data_we && (rx_data_waddr == h_rx_slot));

      // Mirror active entry busy bit (meta written by single-port way_meta_ram)
      if (!sw_load) begin
        ent_busy[cur_set_d][cur_way_d] <= (state_d != DIR_I || valid_d);
      end else begin
        state      <= sw_found ? decode_dir_state(sw_meta_q[2:0]) : DIR_I;
        owner      <= sw_found ? sw_meta_q[3 +: TILE_ID_W] : '0;
        sharers    <= sw_found ? sw_meta_q[3+TILE_ID_W +: TILE_COUNT] : '0;
        valid      <= sw_found ? sw_meta_q[DIR_VALID_BIT] : 1'b0;
        dline      <= {sw_laddr, {OFFSET_W{1'b0}}};
        line_dirty <= sw_found ? sw_meta_q[DIR_META_W-1] : 1'b0;
        cur_idx    <= sw_idx;
        if (!sw_found) begin
          ent_busy[sw_idx[4:2]][sw_idx[1:0]] <= 1'b1;
          ent_plru[sw_idx[4:2]]              <= plru_mru(ent_plru[sw_idx[4:2]], sw_idx[1:0]);
        end
      end

      if (touch) begin
        ent_plru[touch_idx[4:2]] <= plru_mru(ent_plru[touch_idx[4:2]], touch_idx[1:0]);
      end

      // TX queue + serializer
      if (tx_push_ok) begin
        txq_msg[tx_wr]   <= iss0_msg;   txq_dst[tx_wr]   <= iss0_dst;
        txq_laddr[tx_wr] <= iss0_laddr;
        txq_we[tx_wr]    <= iss0_we;    txq_excl[tx_wr]  <= iss0_excl;
        if (iss_n == 2'd2) begin
          txq_msg[tx_wr + 2'd1]   <= iss1_msg;   txq_dst[tx_wr + 2'd1]   <= iss1_dst;
          txq_laddr[tx_wr + 2'd1] <= iss1_laddr;
          txq_we[tx_wr + 2'd1]    <= iss1_we;    txq_excl[tx_wr + 2'd1]  <= iss1_excl;
        end
        tx_wr <= tx_wr + iss_n;
      end
      bank_pending <= bank_pending + (bank_req_valid ? 4'd1 : 4'd0) - (bank_rsp_ready ? 4'd1 : 4'd0);
`ifndef SYNTHESIS
      if (bank_rsp_ready && (bank_pending == 4'd0))
        $error("[A_BANK_RSP_WITHOUT_REQ] bank response with no outstanding request");
      if (bank_pending >= 4'd15)
        $error("[A_BANK_PENDING_OVF] bank request scoreboard saturated");
`endif
      if (tx_pop) tx_rd <= tx_rd + 2'd1;
      tx_cnt <= tx_cnt + (tx_push_ok ? {1'b0, iss_n} : 3'd0) - (tx_pop ? 3'd1 : 3'd0);
      if (iss_n != 2'd0 && !tx_push_ok) begin
        // retried next cycle: the combinational outputs were discarded above
      end

      if (!tx_busy) begin
        if (tx_cnt > 3'd0) begin
          tx_busy      <= 1'b1;
          tx_flt       <= 4'd0;
          tx_cur_msg   <= txq_msg[tx_rd];
          tx_cur_dst   <= txq_dst[tx_rd];
          tx_cur_laddr <= txq_laddr[tx_rd];
          tx_cur_we    <= txq_we[tx_rd];
          tx_cur_excl  <= txq_excl[tx_rd];
          tx_len       <= msg_to_len(txq_msg[tx_rd]);
        end
      end else if (tx_pop) begin
        tx_busy <= 1'b0;
        tx_flt  <= 4'd0;
      end else begin
        tx_flt <= tx_flt + 4'd1;
      end

      // RX reassembly into per-VC mailbox (payload in BRAM, meta in rxq_meta_ram)
      if (noc_req_valid) begin
        if (!rx_active) begin
          if (noc_req_flit[HDR_HEAD]) begin
            rx_hdr_msg   <= decode_msg(noc_req_flit[HDR_MSG_HI:HDR_MSG_LO]);
            rx_hdr_src   <= noc_req_flit[HDR_SRC_LO +: TILE_ID_W];
            rx_hdr_laddr <= noc_req_flit[HDR_ADDR_HI : HDR_ADDR_LO + OFFSET_W];
            rx_hdr_we    <= noc_req_flit[HDR_WE];
            rx_hdr_excl  <= noc_req_flit[HDR_EXCL];
            if (noc_req_flit[HDR_LEN_HI:HDR_LEN_LO] == 6'd1) begin
              if (!rx_unblock_stale) begin
                rxq_wr[rx_push_vc] <= rxq_wr[rx_push_vc] + 2'd1;
              end
            end else begin
              rx_active <= 1'b1;
              rx_flt    <= 4'd1;
            end
          end
        end else begin
          if (rx_flt == 4'd8) begin
            rx_active <= 1'b0;
            rxq_wr[rx_push_vc] <= rxq_wr[rx_push_vc] + 2'd1;
          end else begin
            rx_flt <= rx_flt + 4'd1;
          end
        end
      end

      if (pop) rxq_rd[h_vc] <= rxq_rd[h_vc] + 2'd1;
      for (int vc = 0; vc < 4; vc++) begin
        rxq_cnt[vc] <= rxq_cnt[vc]
                     + ((rx_publish && vc == int'(rx_push_vc)) ? 3'd1 : 3'd0)
                     - ((pop        && vc == int'(h_vc))       ? 3'd1 : 3'd0);
      end
      if (rx_publish && rxq_cnt[rx_push_vc] >= 3'(RXQ_DEPTH) &&
          !(pop && h_vc == rx_push_vc)) rx_oflow_o <= 1'b1;

`ifndef SYNTHESIS
      if (dfw_dup)
        $error("[A_DATAFWD_SINGLE] duplicate DATAFWD for 0x%0h from tile %0d", h_addr, h_src);
      if (invack_unsol)
        $error("[A_INVACK_UNSOLICITED] INVACK from tile %0d for 0x%0h was never sent an INV", h_src, h_addr);
      if (invack_unmatch)
        $error("[A_INVACK_UNMATCHED] INVACK from tile %0d for 0x%0h with no outstanding INV", h_src, h_addr);
`endif
    end
  end

  always_comb begin
    rx_publish       = 1'b0;
    rx_push_vc       = VC_REQ;
    rx_unblock_stale = 1'b0;
    if (noc_req_valid) begin
      if (!rx_active) begin
        rx_push_vc = msg_to_vc(decode_msg(noc_req_flit[HDR_MSG_HI:HDR_MSG_LO]));
        rx_unblock_stale = noc_req_flit[HDR_HEAD] &&
                           (noc_req_flit[HDR_LEN_HI:HDR_LEN_LO] == 6'd1) &&
                           (decode_msg(noc_req_flit[HDR_MSG_HI:HDR_MSG_LO]) == MSG_UNBLOCK) &&
                           unblock_is_stale(noc_req_flit[HDR_SRC_LO +: TILE_ID_W],
                                            noc_req_flit[HDR_ADDR_HI : HDR_ADDR_LO + OFFSET_W]);
        rx_publish = noc_req_flit[HDR_HEAD] &&
                     (noc_req_flit[HDR_LEN_HI:HDR_LEN_LO] == 6'd1) &&
                     !rx_unblock_stale;
      end else begin
        rx_push_vc = msg_to_vc(rx_hdr_msg);
        rx_publish = (rx_flt == 4'd8);
      end
    end
    tx_cur_data = txq_data[tx_rd];
  end

  always_comb begin
    noc_rsp_valid = tx_busy;
    noc_rsp_flit  = '0;
    if (tx_busy) begin
      if (tx_flt == 4'd0) begin
        noc_rsp_flit = mk_hdr(tx_cur_msg, tx_cur_dst, {tx_cur_laddr, {OFFSET_W{1'b0}}}, tx_cur_we, tx_cur_excl);
      end else begin
        case (tx_flt)
          4'd1: noc_rsp_flit = tx_cur_data[ 63:  0];
          4'd2: noc_rsp_flit = tx_cur_data[127: 64];
          4'd3: noc_rsp_flit = tx_cur_data[191:128];
          4'd4: noc_rsp_flit = tx_cur_data[255:192];
          4'd5: noc_rsp_flit = tx_cur_data[319:256];
          4'd6: noc_rsp_flit = tx_cur_data[383:320];
          4'd7: noc_rsp_flit = tx_cur_data[447:384];
          4'd8: noc_rsp_flit = tx_cur_data[511:448];
          default: ;
        endcase
      end
    end
  end

  assign dir_state_o    = state;
  assign owner_o        = owner;
  assign sharers_o      = sharers;
  assign dline_o        = dline;
  assign pending_op_o   = pending_op;
  assign req_tile_o     = req_tile;
  assign rxq_empty_o    = rxq_empty;
  assign rx_msg_o       = h_msg;
  assign rx_src_o       = h_src;
  assign dtr_busy       = (state != DIR_I && state != DIR_S && state != DIR_E && state != DIR_M);
  assign valid_o        = valid;
  assign dir_probe_word = (PROBE_EN && ent_busy[dir_probe_idx[4:2]][dir_probe_idx[1:0]])
    ? {{(32-DIR_USED_W){1'b0}}, probe_meta_rd[dir_probe_idx[1:0]][DIR_USED_W-1:0]}
    : 32'd0;
  assign dir_probe_tag  = (PROBE_EN && ent_busy[dir_probe_idx[4:2]][dir_probe_idx[1:0]])
    ? addr_of(probe_meta_rd[dir_probe_idx[1:0]][DIR_USED_W +: TAG_W], dir_probe_idx[4:2])
    : 32'd0;

  always_comb begin
    for (int vc = 0; vc < NUM_VCS; vc++)
      rx_vc_occ_o[vc] = {5'd0, rxq_cnt[vc]};
  end

  wire _unused_ok = &{1'b0, DMA_EN, PROBE_EN, bank_rsp_rstrb, bank_rsp_rlast, rx_hdr_excl, sw_meta_q[DIR_USED_W +: TAG_W], dir_probe_idx, probe_meta_rd[0], 1'b0};
endmodule

`endif
