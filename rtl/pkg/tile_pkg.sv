`timescale 1ns/1ps
// tile_pkg.sv — Shared package for 2x2 Cache-Coherent Tiled Multicore NoC
// Target: AMD/Xilinx ZedBoard (XC7Z020-CLG484-1) @ 100 MHz
`ifndef TILE_PKG_SV
`define TILE_PKG_SV

package tile_pkg;
  /* verilator lint_off UNUSEDPARAM */
  // 2x2 Mesh configuration (N = 2 -> 4 CPU tiles)
  localparam int N          = 2;
  localparam int TILE_COUNT = N * N;                 // 4
  localparam int TILE_ID_W  = $clog2(TILE_COUNT);    // 2
  localparam int SHARER_W   = TILE_COUNT;            // 4

  // Cache geometry
  localparam int LINE_BYTES   = 64;
  localparam int LINE_BITS    = LINE_BYTES * 8;      // 512
  localparam int ADDR_W       = 32;
  localparam int OFFSET_W     = 6;                   // addr[5:0]
  localparam int L1_SET_W     = 2;                   // addr[7:6]
  localparam int L1_SETS      = 4;
  localparam int L1_WAYS      = 4;
  localparam int L2_SET_W     = 3;                   // addr[10:8]
  localparam int L2_SETS      = 8;
  localparam int L2_WAYS      = 4;
  localparam int L2_LINES     = L2_SETS * L2_WAYS;   // 32

  // Address field positions
  localparam int L1_SET_LO    = 6;
  localparam int L1_SET_HI    = 7;
  localparam int L2_SET_LO    = 8;
  localparam int L2_SET_HI    = 10;
  localparam int HOME_LO      = 11;
  localparam int HOME_HI      = HOME_LO + TILE_ID_W - 1; // 12 for 2x2

  // Non-contiguous L2 tag: {addr[31:HOME_HI+1], addr[7:6]}
  localparam int L1_TAG_W     = ADDR_W - (L1_SET_HI + 1); // 24
  localparam int L2_ADDR_TAG_W = (ADDR_W - HOME_HI - 1) + L1_SET_W; // 21
  localparam int L2_LINE_W    = 1 + L2_ADDR_TAG_W + 1;
  localparam int PLRU_BITS    = 3;

  // Directory entry layout (2x2: 3 + 2 + 4 + 1 = 10 used bits)
  localparam int DIR_USED_W   = 3 + TILE_ID_W + TILE_COUNT + 1;
  localparam int DIR_ENTRY_W  = 32;

  typedef enum logic [2:0] {
    DIR_I        = 3'b000,
    DIR_S        = 3'b001,
    DIR_E        = 3'b010,
    DIR_M        = 3'b011,
    DIR_MEM_WAIT = 3'b100,
    DIR_FWD_WAIT = 3'b101,
    DIR_INV_WAIT = 3'b110,
    DIR_EVICT    = 3'b111
  } dir_state_t;

  // Core-to-L1 request command encoding (LLD req_type[1:0])
  typedef enum logic [1:0] {
    CORE_LOAD  = 2'd0,
    CORE_STORE = 2'd1,
    CORE_FLUSH = 2'd2,
    CORE_RSVD  = 2'd3
  } core_req_e;

  typedef enum logic [3:0] {
    L1_I    = 4'd0,
    L1_S    = 4'd1,
    L1_E    = 4'd2,
    L1_M    = 4'd3,
    L1_IS_D = 4'd4,
    L1_IM_D = 4'd5,
    L1_SM_D = 4'd6,
    L1_EI_A = 4'd7,
    L1_MI_A = 4'd8
  } l1_state_t;

  typedef enum logic [3:0] {
    MSG_GETS      = 4'b0000,
    MSG_GETM      = 4'b0001,
    MSG_PUTS      = 4'b0010,
    MSG_PUTM      = 4'b0011,
    MSG_UNBLOCK   = 4'b0100,
    MSG_INV       = 4'b0101,
    MSG_INVACK    = 4'b0110,
    MSG_DATA      = 4'b0111,
    MSG_FWD_GETS  = 4'b1000,
    MSG_FWD_GETM  = 4'b1001,
    MSG_DATAFWD   = 4'b1010,
    MSG_PUTACK    = 4'b1011,
    MSG_DMA_WRITE = 4'b1100,
    MSG_DMA_ACK   = 4'b1101,
    MSG_RSVD0     = 4'b1110,
    MSG_RSVD1     = 4'b1111
  } msg_type_t;

  typedef enum logic [1:0] {
    VC_REQ  = 2'd0,
    VC_FWD  = 2'd1,
    VC_RESP = 2'd2,
    VC_INV  = 2'd3
  } vc_id_t;

  localparam int NUM_VCS      = 4;
  localparam int VC_DEPTH     = 4;
  localparam int CREDIT_W     = 4;

  // 64-bit Flit layout
  localparam int FLIT_W       = 64;
  localparam int BODY_FLITS   = 8;
  localparam int LINE_PKT_LEN = 9;

  localparam int HDR_DEST_HI = 63, HDR_DEST_LO = 56;
  localparam int HDR_SRC_HI  = 55, HDR_SRC_LO  = 48;
  localparam int HDR_MSG_HI  = 47, HDR_MSG_LO  = 44;
  localparam int HDR_VC_HI   = 43, HDR_VC_LO   = 42;
  localparam int HDR_HEAD    = 41;
  localparam int HDR_TAIL    = 40;
  localparam int HDR_WE      = 39;
  localparam int HDR_EXCL    = 38;
  localparam int HDR_LEN_HI  = 37, HDR_LEN_LO  = 32;
  localparam int HDR_ADDR_HI = 31, HDR_ADDR_LO = 0;

  // Router parameters
  localparam int NUM_PORTS  = 5;
  typedef enum logic [2:0] {
    PORT_LOCAL = 3'd0,
    PORT_N     = 3'd1,
    PORT_S     = 3'd2,
    PORT_E     = 3'd3,
    PORT_W     = 3'd4
  } port_id_t;

  localparam int AGE_THRESH = 5;
  localparam int AGE_W      = 3;

  typedef enum logic [2:0] {
    POP_NONE = 3'b000,
    POP_GETS = 3'b001,
    POP_GETM = 3'b010,
    POP_PUT  = 3'b011,
    POP_DMA  = 3'b100
  } pending_op_t;

  typedef enum logic [1:0] {
    EVICT_NONE         = 2'b00,
    EVICT_INV_SHARERS  = 2'b01,
    EVICT_RECALL_OWNER = 2'b10,
    EVICT_WRITE_BACK   = 2'b11
  } evict_sub_t;

  typedef enum logic [1:0] {
    SRC_TAP    = 2'd0,
    SRC_REMOTE = 2'd1,
    SRC_L1     = 2'd2
  } bank_src_e;

  function automatic vc_id_t msg_to_vc(input msg_type_t m);
    case (m)
      MSG_GETS, MSG_GETM, MSG_PUTS, MSG_PUTM, MSG_DMA_WRITE: msg_to_vc = VC_REQ;
      MSG_FWD_GETS, MSG_FWD_GETM:                             msg_to_vc = VC_FWD;
      MSG_UNBLOCK, MSG_INVACK, MSG_DATA, MSG_DATAFWD,
      MSG_PUTACK, MSG_DMA_ACK:                                 msg_to_vc = VC_RESP;
      MSG_INV:                                                 msg_to_vc = VC_INV;
      default:                                                 msg_to_vc = VC_REQ;
    endcase
  endfunction

  function automatic logic [5:0] msg_to_len(input msg_type_t m);
    case (m)
      MSG_PUTM, MSG_DATA, MSG_DATAFWD, MSG_DMA_WRITE: msg_to_len = 6'd9;
      default:                                          msg_to_len = 6'd1;
    endcase
  endfunction

  function automatic msg_type_t decode_msg(input logic [3:0] raw);
    case (raw)
      4'b0000: decode_msg = MSG_GETS;
      4'b0001: decode_msg = MSG_GETM;
      4'b0010: decode_msg = MSG_PUTS;
      4'b0011: decode_msg = MSG_PUTM;
      4'b0100: decode_msg = MSG_UNBLOCK;
      4'b0101: decode_msg = MSG_INV;
      4'b0110: decode_msg = MSG_INVACK;
      4'b0111: decode_msg = MSG_DATA;
      4'b1000: decode_msg = MSG_FWD_GETS;
      4'b1001: decode_msg = MSG_FWD_GETM;
      4'b1010: decode_msg = MSG_DATAFWD;
      4'b1011: decode_msg = MSG_PUTACK;
      4'b1100: decode_msg = MSG_DMA_WRITE;
      4'b1101: decode_msg = MSG_DMA_ACK;
      4'b1110: decode_msg = MSG_RSVD0;
      default: decode_msg = MSG_RSVD1;
    endcase
  endfunction

  function automatic core_req_e decode_core_req(input logic [1:0] raw);
    case (raw)
      2'd0:    decode_core_req = CORE_LOAD;
      2'd1:    decode_core_req = CORE_STORE;
      2'd2:    decode_core_req = CORE_FLUSH;
      default: decode_core_req = CORE_RSVD;
    endcase
  endfunction
  /* verilator lint_on UNUSEDPARAM */
endpackage

`endif
