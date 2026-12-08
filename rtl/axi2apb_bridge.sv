// -----------------------------------------------------------------------------
// axi2apb_bridge : AXI4 slave to APB4 master bridge
// See docs/amba_bridge_spec.md.
//   - one write and one read transaction in flight (AW/AR accepted only when idle)
//   - FIXED / INCR / WRAP bursts, 32-bit beats only (AxSIZE = 2), up to 16 beats
//   - each beat becomes one APB4 transfer on one of 4 slaves (4 KB windows)
//   - round-robin arbitration between the write and read engines on the APB port
// -----------------------------------------------------------------------------
module axi2apb_bridge #(
  parameter logic [31:0] BASE = 32'h4000_0000       // 4 slaves x 4 KB
)(
  input  logic        clk,
  input  logic        rst_n,
  // AXI4 slave: write address
  input  logic [3:0]  awid,
  input  logic [31:0] awaddr,
  input  logic [7:0]  awlen,
  input  logic [2:0]  awsize,
  input  logic [1:0]  awburst,
  input  logic [2:0]  awprot,
  input  logic        awvalid,
  output logic        awready,
  // write data
  input  logic [31:0] wdata,
  input  logic [3:0]  wstrb,
  input  logic        wlast,
  input  logic        wvalid,
  output logic        wready,
  // write response
  output logic [3:0]  bid,
  output logic [1:0]  bresp,
  output logic        bvalid,
  input  logic        bready,
  // read address
  input  logic [3:0]  arid,
  input  logic [31:0] araddr,
  input  logic [7:0]  arlen,
  input  logic [2:0]  arsize,
  input  logic [1:0]  arburst,
  input  logic [2:0]  arprot,
  input  logic        arvalid,
  output logic        arready,
  // read data
  output logic [3:0]  rid,
  output logic [31:0] rdata,
  output logic [1:0]  rresp,
  output logic        rlast,
  output logic        rvalid,
  input  logic        rready,
  // APB4 master
  output logic [3:0]  psel,
  output logic        penable,
  output logic        pwrite,
  output logic [31:0] paddr,
  output logic [31:0] pwdata,
  output logic [3:0]  pstrb,
  output logic [2:0]  pprot,
  input  logic [127:0] prdata_i,       // slave n read data = prdata_i[32*n +: 32]
  input  logic [3:0]  pready_i,
  input  logic [3:0]  pslverr_i
);

  localparam logic [1:0] RESP_OKAY = 2'b00, RESP_SLVERR = 2'b10, RESP_DECERR = 2'b11;
  localparam logic [1:0] BURST_FIXED = 2'b00, BURST_INCR = 2'b01, BURST_WRAP = 2'b10;
  localparam logic [31:0] MAP_END = BASE + 32'h0000_4000;      // exclusive

  // ---------------------------------------------------------------- helpers
  function automatic logic in_map(input logic [31:0] a);
    in_map = (a >= BASE) && (a < MAP_END - 32'd4);
  endfunction

  function automatic logic bad_attr(input logic [2:0] size, input logic [7:0] len,
                                    input logic [1:0] burst, input logic [31:0] a);
    bad_attr = (size != 3'd2) || (len > 8'd15) || (a[1:0] != 2'b00) || (burst == 2'b11) ||
               ((burst == BURST_WRAP) && !(len == 8'd1 || len == 8'd3 || len == 8'd7 || len == 8'd15));
  endfunction

  function automatic logic [31:0] next_addr(input logic [31:0] a, input logic [7:0] len,
                                            input logic [1:0] burst);
    logic [31:0] wmask;
    begin
      wmask = ({24'd0, len} << 2) - 32'd1;                      // wrap window size - 1
      case (burst)
        BURST_FIXED: next_addr = a;
        BURST_WRAP:  next_addr = (a & ~wmask) | ((a + 32'd4) & wmask);
        default:     next_addr = a + 32'd4;
      endcase
    end
  endfunction

  // ---------------------------------------------------------------- write engine
  localparam logic [1:0] W_IDLE = 2'd0, W_DATA = 2'd1, W_REQ = 2'd2, W_RESP = 2'd3;
  logic [1:0]  w_state, w_burst, w_resp, w_beat_resp;
  logic [3:0]  w_id, w_wstrb;
  logic [31:0] w_addr, w_wdata;
  logic [2:0]  w_prot;
  logic [7:0]  w_len, w_cnt;
  logic        w_bad, w_beat_done;
  logic        wr_done;
  logic        ap_err;
  logic [31:0] ap_rdata;

  assign awready = (w_state == W_IDLE);
  assign wready  = (w_state == W_DATA);
  assign bvalid  = (w_state == W_RESP);
  assign bid     = w_id;
  assign bresp   = w_resp;

  always_comb begin
    w_beat_done = 1'b0;
    w_beat_resp = RESP_OKAY;
    if (w_state == W_DATA && wvalid) begin
      if (w_bad)                begin w_beat_done = 1'b1; w_beat_resp = RESP_SLVERR; end
      else if (!in_map(w_addr)) begin w_beat_done = 1'b1; w_beat_resp = RESP_DECERR; end
    end else if (w_state == W_REQ && wr_done) begin
      w_beat_done = 1'b1;
      w_beat_resp = ap_err ? RESP_SLVERR : RESP_OKAY;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      w_state <= W_IDLE; w_id <= '0; w_addr <= '0; w_len <= '0; w_cnt <= '0; w_burst <= '0;
      w_prot <= '0; w_bad <= 1'b0; w_resp <= RESP_OKAY; w_wdata <= '0; w_wstrb <= '0;
    end else begin
      case (w_state)
        W_IDLE: if (awvalid) begin
          w_id <= awid; w_addr <= awaddr; w_len <= awlen; w_burst <= awburst; w_prot <= awprot;
          w_bad <= bad_attr(awsize, awlen, awburst, awaddr);
          w_cnt <= 8'd0; w_resp <= RESP_OKAY; w_state <= W_DATA;
        end
        W_DATA: if (wvalid) begin
          w_wdata <= wdata; w_wstrb <= wstrb;
          if (!w_beat_done) w_state <= W_REQ;
        end
        W_RESP: if (bready) w_state <= W_IDLE;
        default: ;
      endcase
      if (w_beat_done) begin
        w_resp <= w_beat_resp;
        if (w_cnt == w_len) w_state <= W_RESP;
        else begin
          w_cnt  <= w_cnt + 8'd1;
          w_addr <= next_addr(w_addr, w_len, w_burst);
          w_state <= W_DATA;
        end
      end
    end
  end

  // ---------------------------------------------------------------- read engine
  localparam logic [1:0] R_IDLE = 2'd0, R_BEAT = 2'd1, R_REQ = 2'd2, R_RESP = 2'd3;
  logic [1:0]  r_state, r_burst, rresp_q;
  logic [3:0]  r_id;
  logic [31:0] r_addr, rdata_q;
  logic [2:0]  r_prot;
  logic [7:0]  r_len, r_cnt;
  logic        r_bad, rd_done;
  wire         r_last_true = (r_cnt == r_len);

  assign arready = (r_state == R_IDLE);
  assign rvalid  = (r_state == R_RESP);
  assign rid     = r_id;
  assign rdata   = rdata_q;
  assign rresp   = rresp_q;
  assign rlast   = (r_cnt[2:0] == r_len[2:0]);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      r_state <= R_IDLE; r_id <= '0; r_addr <= '0; r_len <= '0; r_cnt <= '0; r_burst <= '0;
      r_prot <= '0; r_bad <= 1'b0; rdata_q <= '0; rresp_q <= RESP_OKAY;
    end else begin
      case (r_state)
        R_IDLE: if (arvalid) begin
          r_id <= arid; r_addr <= araddr; r_len <= arlen; r_burst <= arburst; r_prot <= arprot;
          r_bad <= bad_attr(arsize, arlen, arburst, araddr);
          r_cnt <= 8'd0; r_state <= R_BEAT;
        end
        R_BEAT: begin
          if (r_bad)                begin rdata_q <= '0; rresp_q <= RESP_SLVERR; r_state <= R_RESP; end
          else if (!in_map(r_addr)) begin rdata_q <= '0; rresp_q <= RESP_DECERR; r_state <= R_RESP; end
          else                      r_state <= R_REQ;
        end
        R_REQ: if (rd_done) begin
          rdata_q <= ap_rdata;
          rresp_q <= ap_err ? RESP_SLVERR : RESP_OKAY;
          r_state <= R_RESP;
        end
        R_RESP: if (rready) begin
          if (r_last_true) r_state <= R_IDLE;
          else begin
            r_cnt  <= r_cnt + 8'd1;
            r_addr <= next_addr(r_addr, r_len, r_burst);
            r_state <= R_BEAT;
          end
        end
        default: ;
      endcase
    end
  end

  // ---------------------------------------------------------------- APB master (shared)
  localparam logic [1:0] A_IDLE = 2'd0, A_SETUP = 2'd1, A_ACCESS = 2'd2, A_DONE = 2'd3;
  logic [1:0]  a_state;
  logic        a_is_wr, last_rd;
  logic [31:0] a_addr, a_wdata, a_rdata;
  logic [3:0]  a_strb;
  logic [2:0]  a_prot, wait_cnt;
  logic        a_err;

  wire        wr_req = (w_state == W_REQ);
  wire        rd_req = (r_state == R_REQ);
  wire [1:0]  a_idx  = a_addr[13:12];                          // 4 KB windows from BASE
  wire        pready_sel  = pready_i[a_idx];
  wire [31:0] prdata_sel  = prdata_i[a_idx*32 +: 32];
  wire        pslverr_sel = pslverr_i[a_idx];
  wire        pready_eff  = pready_sel || (wait_cnt == 3'd7);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      a_state <= A_IDLE; a_is_wr <= 1'b0; last_rd <= 1'b0; a_addr <= '0; a_wdata <= '0;
      a_rdata <= '0; a_strb <= '0; a_prot <= '0; wait_cnt <= '0; a_err <= 1'b0;
    end else begin
      case (a_state)
        A_IDLE: begin
          if (wr_req && (!rd_req || last_rd)) begin
            a_is_wr <= 1'b1; a_addr <= w_addr; a_wdata <= w_wdata;
            a_strb  <= {w_wstrb[0], w_wstrb[1], w_wstrb[2], w_wstrb[3]};
            a_prot  <= w_prot; a_state <= A_SETUP;
          end else if (rd_req) begin
            a_is_wr <= 1'b0; a_addr <= r_addr; a_wdata <= '0; a_strb <= '0;
            a_prot  <= r_prot; a_state <= A_SETUP;
          end
        end
        A_SETUP:  begin wait_cnt <= '0; a_state <= A_ACCESS; end
        A_ACCESS: begin
          if (pready_eff) begin
            a_rdata <= prdata_sel; a_err <= pslverr_sel;
            last_rd <= !a_is_wr;   a_state <= A_DONE;
          end else wait_cnt <= wait_cnt + 3'd1;
        end
        A_DONE: a_state <= A_IDLE;
        default: ;
      endcase
    end
  end

  assign psel    = (a_state == A_SETUP || a_state == A_ACCESS) ? (4'b0001 << a_idx) : 4'b0000;
  assign penable = (a_state == A_ACCESS);
  assign pwrite  = a_is_wr;
  assign paddr   = a_addr;
  assign pwdata  = a_wdata;
  assign pstrb   = a_strb;
  assign pprot   = a_prot;
  assign wr_done = (a_state == A_DONE) &&  a_is_wr;
  assign rd_done = (a_state == A_DONE) && !a_is_wr;
  assign ap_rdata = a_rdata;
  assign ap_err   = a_err;

endmodule
