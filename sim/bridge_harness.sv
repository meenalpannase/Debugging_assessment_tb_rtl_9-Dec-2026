// Plain-SV (Icarus Verilog) validation harness for axi2apb_bridge.
// Independent expected-value model, 4 APB slave models (wait states, error window),
// AXI master tasks and 14 scenarios (TEST=0..13) that mirror the UVM tests in tb/.
`timescale 1ns/1ps
module bridge_harness;
  parameter TEST   = 0;
  parameter NTXN   = 40;
  parameter MAXCYC = 600000;
  localparam [31:0] BASE = 32'h4000_0000;

  reg clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  // ------------------------------------------------------------------ AXI + APB nets
  reg  [3:0] awid = 0;  reg [31:0] awaddr = 0;  reg [7:0] awlen = 0;  reg [2:0] awsize = 0;
  reg  [1:0] awburst = 0;  reg [2:0] awprot = 0;  reg awvalid = 0;  wire awready;
  reg  [31:0] wdata = 0;  reg [3:0] wstrb = 0;  reg wlast = 0;  reg wvalid = 0;  wire wready;
  wire [3:0] bid;  wire [1:0] bresp;  wire bvalid;  reg bready = 0;
  reg  [3:0] arid = 0;  reg [31:0] araddr = 0;  reg [7:0] arlen = 0;  reg [2:0] arsize = 0;
  reg  [1:0] arburst = 0;  reg [2:0] arprot = 0;  reg arvalid = 0;  wire arready;
  wire [3:0] rid;  wire [31:0] rdata;  wire [1:0] rresp;  wire rlast, rvalid;  reg rready = 0;
  wire [3:0] psel;  wire penable, pwrite;  wire [31:0] paddr, pwdata;  wire [3:0] pstrb;  wire [2:0] pprot;
  wire [127:0] prdata_i;  wire [3:0] pready_i, pslverr_i;

  axi2apb_bridge dut (.clk(clk), .rst_n(rst_n),
    .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize), .awburst(awburst), .awprot(awprot),
    .awvalid(awvalid), .awready(awready),
    .wdata(wdata), .wstrb(wstrb), .wlast(wlast), .wvalid(wvalid), .wready(wready),
    .bid(bid), .bresp(bresp), .bvalid(bvalid), .bready(bready),
    .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize), .arburst(arburst), .arprot(arprot),
    .arvalid(arvalid), .arready(arready),
    .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast), .rvalid(rvalid), .rready(rready),
    .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr), .pwdata(pwdata),
    .pstrb(pstrb), .pprot(pprot), .prdata_i(prdata_i), .pready_i(pready_i), .pslverr_i(pslverr_i));

  // ------------------------------------------------------------------ knobs
  integer seed, seed_in, wait_min = 0, wait_max = 2, err_en = 0;
  reg [31:0] err_lo = 0, err_hi = 0;
  integer aw_dly = 0, w_gap = 0, b_dly = 0, r_dly = 0;

  function [31:0] init_val(input integer k);
    init_val = (k * 32'h0101_0101) ^ 32'h5A5A_5A5A;
  endfunction

  // ------------------------------------------------------------------ APB slave models
  genvar gi;
  generate for (gi = 0; gi < 4; gi = gi + 1) begin : slv
    reg [31:0] mem [0:1023];
    integer w_left = 0, sd = 1000 + gi, j;
    reg [31:0] cur;
    wire sel = psel[gi];
    wire act = sel && penable;
    wire rdy = act && (w_left == 0);
    wire err = rdy && (err_en != 0) && (paddr >= err_lo) && (paddr <= err_hi);
    assign pready_i[gi]           = rdy;
    assign pslverr_i[gi]          = err;
    assign prdata_i[gi*32 +: 32]  = (rdy && !pwrite) ? mem[paddr[11:2]] : 32'hDEAD_BEEF;
    initial for (j = 0; j < 1024; j = j + 1) mem[j] = init_val(gi * 1024 + j);
    always @(posedge clk) begin
      if (sel && !penable)
        w_left <= wait_min + ({$random(sd)} % (wait_max - wait_min + 1));
      else if (act) begin
        if (w_left != 0) w_left <= w_left - 1;
        else if (pwrite && !err) begin
          cur = mem[paddr[11:2]];
          if (pstrb[0]) cur[7:0]   = pwdata[7:0];
          if (pstrb[1]) cur[15:8]  = pwdata[15:8];
          if (pstrb[2]) cur[23:16] = pwdata[23:16];
          if (pstrb[3]) cur[31:24] = pwdata[31:24];
          mem[paddr[11:2]] <= cur;
        end
      end
    end
  end endgenerate

  // ------------------------------------------------------------------ expected-value model
  reg [31:0] smem [0:4095];                      // shadow memory, word index = (addr-BASE)>>2
  integer k0;
  initial for (k0 = 0; k0 < 4096; k0 = k0 + 1) smem[k0] = init_val(k0);

  function in_map(input [31:0] a);   in_map = (a >= BASE) && (a < BASE + 32'h4000); endfunction
  function exp_bad(input [2:0] size, input [7:0] len, input [1:0] burst, input [31:0] a);
    exp_bad = (size != 2) || (len > 15) || (a[1:0] != 0) || (burst == 3) ||
              (burst == 2 && !(len == 1 || len == 3 || len == 7 || len == 15));
  endfunction
  function [31:0] exp_next(input [31:0] a, input [7:0] len, input [1:0] burst);
    reg [31:0] ws, lo;
    begin
      ws = (len + 1) * 4;  lo = (a / ws) * ws;
      case (burst)
        0: exp_next = a;
        1: exp_next = a + 4;
        default: begin exp_next = a + 4; if (exp_next >= lo + ws) exp_next = lo; end
      endcase
    end
  endfunction
  function [1:0] beat_resp(input [31:0] a, input bad);
    if (bad) beat_resp = 2'b10;
    else if (!in_map(a)) beat_resp = 2'b11;
    else if (err_en != 0 && a >= err_lo && a <= err_hi) beat_resp = 2'b10;
    else beat_resp = 2'b00;
  endfunction

  // ------------------------------------------------------------------ error reporting
  integer errors = 0, txns = 0;
  string  first_err = "";
  task report(input string m);
    begin errors = errors + 1; if (first_err == "") first_err = m; if (errors <= 6) $display("ERRLOG t=%0d %0s", $time, m); end
  endtask

  // expected APB transfers (separate FIFOs for writes and reads; the bridge keeps order per type)
  reg [31:0] xw_addr [0:16383], xw_data [0:16383];  reg [3:0] xw_strb [0:16383];
  reg [31:0] xr_addr [0:16383];
  integer xw_h = 0, xw_t = 0, xr_h = 0, xr_t = 0;

  always @(posedge clk) if (rst_n && (|psel) && penable && (|(pready_i & psel))) begin
    if (pwrite) begin
      if (xw_h == xw_t) report($sformatf("APB_EXTRA write at %h with no expected write", paddr));
      else begin
        if (paddr  !== xw_addr[xw_h % 16384]) report($sformatf("APB_ADDR write exp=%h act=%h", xw_addr[xw_h % 16384], paddr));
        if (pwdata !== xw_data[xw_h % 16384]) report($sformatf("APB_WDATA addr=%h exp=%h act=%h", paddr, xw_data[xw_h % 16384], pwdata));
        if (pstrb  !== xw_strb[xw_h % 16384]) report($sformatf("APB_STRB addr=%h exp=%b act=%b", paddr, xw_strb[xw_h % 16384], pstrb));
        xw_h = xw_h + 1;
      end
    end else begin
      if (xr_h == xr_t) report($sformatf("APB_EXTRA read at %h with no expected read", paddr));
      else begin
        if (paddr !== xr_addr[xr_h % 16384]) report($sformatf("APB_ADDR read exp=%h act=%h", xr_addr[xr_h % 16384], paddr));
        xr_h = xr_h + 1;
      end
    end
  end

  // ------------------------------------------------------------------ AXI master tasks
  reg [31:0] wa [0:255];  reg [31:0] wd [0:255];  reg [3:0] ws [0:255];  reg [1:0] wr_r [0:255];
  reg [31:0] ra [0:255];  reg [1:0] rr_r [0:255];  reg [31:0] rd_x [0:255];

  task do_write(input [3:0] id, input [31:0] addr, input [7:0] len, input [2:0] size,
                input [1:0] burst, input integer smode);
    integer k, widx;  reg bad;  reg [31:0] a;  reg [1:0] eb, r;  reg [31:0] cur;
    begin
      bad = exp_bad(size, len, burst, addr);
      a = addr;  eb = 0;
      for (k = 0; k <= len; k = k + 1) begin
        wd[k] = $random(seed);
        ws[k] = (smode != 0) ? ($random(seed) & 4'hF) : 4'hF;
        r = beat_resp(a, bad);
        if (eb == 0) eb = r;
        if (!bad) begin
          wa[k] = a;
          if (in_map(a)) begin
            xw_addr[xw_t % 16384] = a;  xw_data[xw_t % 16384] = wd[k];  xw_strb[xw_t % 16384] = ws[k];
            xw_t = xw_t + 1;
            if (r == 0) begin
              widx = (a - BASE) >> 2;  cur = smem[widx];
              if (ws[k][0]) cur[7:0]   = wd[k][7:0];
              if (ws[k][1]) cur[15:8]  = wd[k][15:8];
              if (ws[k][2]) cur[23:16] = wd[k][23:16];
              if (ws[k][3]) cur[31:24] = wd[k][31:24];
              smem[widx] = cur;
            end
          end
          a = exp_next(a, len, burst);
        end
      end
      repeat (aw_dly) @(posedge clk);
      #1 awid = id; awaddr = addr; awlen = len; awsize = size; awburst = burst; awprot = 3'b010; awvalid = 1;
      do @(posedge clk); while (!awready);
      #1 awvalid = 0;
      for (k = 0; k <= len; k = k + 1) begin
        if (w_gap > 0) repeat ({$random(seed)} % (w_gap + 1)) @(posedge clk);
        #1 wdata = wd[k]; wstrb = ws[k]; wlast = (k == len); wvalid = 1;
        do @(posedge clk); while (!wready);
        #1 wvalid = 0; wlast = 0;
      end
      do @(posedge clk); while (!bvalid);
      repeat (b_dly) @(posedge clk);
      #1 bready = 1;
      @(posedge clk);
      if (bid !== id) report($sformatf("BID exp=%0d act=%0d (write addr=%h)", id, bid, addr));
      if (bresp !== eb) report($sformatf("BRESP exp=%0d act=%0d (write addr=%h len=%0d burst=%0d)", eb, bresp, addr, len, burst));
      #1 bready = 0;
      txns = txns + 1;
    end
  endtask

  task do_read(input [3:0] id, input [31:0] addr, input [7:0] len, input [2:0] size, input [1:0] burst);
    integer k;  reg bad;  reg [31:0] a;  reg [1:0] r;
    begin
      bad = exp_bad(size, len, burst, addr);
      a = addr;
      for (k = 0; k <= len; k = k + 1) begin
        r = beat_resp(a, bad);  rr_r[k] = r;  ra[k] = a;
        rd_x[k] = (r == 0) ? smem[(a - BASE) >> 2] : 32'h0;
        if (!bad) begin
          if (in_map(a)) begin xr_addr[xr_t % 16384] = a; xr_t = xr_t + 1; end
          a = exp_next(a, len, burst);
        end
      end
      repeat (aw_dly) @(posedge clk);
      #1 arid = id; araddr = addr; arlen = len; arsize = size; arburst = burst; arprot = 3'b001; arvalid = 1;
      do @(posedge clk); while (!arready);
      #1 arvalid = 0;
      for (k = 0; k <= len; k = k + 1) begin
        do @(posedge clk); while (!rvalid);
        if (r_dly > 0) repeat ({$random(seed)} % (r_dly + 1)) @(posedge clk);
        #1 rready = 1;
        @(posedge clk);
        if (rid !== id) report($sformatf("RID exp=%0d act=%0d (read addr=%h beat %0d)", id, rid, addr, k));
        if (rlast !== (k == len)) report($sformatf("RLAST beat %0d of %0d is %0b (read addr=%h len=%0d)", k, len + 1, rlast, addr, len));
        if (rresp !== rr_r[k]) report($sformatf("RRESP beat %0d exp=%0d act=%0d (read addr=%h)", k, rr_r[k], rresp, addr));
        else if (rr_r[k] == 0 && rdata !== rd_x[k]) report($sformatf("RDATA beat %0d addr=%h exp=%h act=%h", k, ra[k], rd_x[k], rdata));
        #1 rready = 0;
      end
      txns = txns + 1;
    end
  endtask

  // ------------------------------------------------------------------ stimulus helpers
  function [31:0] slave_addr(input integer s, input integer len, input [1:0] burst);
    integer off;
    begin
      if (burst == 1) off = {$random(seed)} % (1024 - len);       // keep INCR inside the 4 KB window
      else            off = {$random(seed)} % 1024;
      slave_addr = BASE + s * 4096 + off * 4;
    end
  endfunction

  integer i, s, l, idx;  reg [1:0] bt;  reg [31:0] ad, win;

  task wr_rd_back(input [3:0] id, input [31:0] addr, input [7:0] len, input [1:0] burst, input integer smode);
    begin
      do_write(id, addr, len, 3'd2, burst, smode);
      do_read (id, addr, len, 3'd2, burst);
    end
  endtask

  // ------------------------------------------------------------------ scenarios
  function string pass_str(input integer e);
    if (e == 0) pass_str = "PASS"; else pass_str = "FAIL";
  endfunction
  // optional trace (+trace): cycle-by-cycle view of the first transfers
  always @(posedge clk) if (rst_n && $test$plusargs("trace") && cyc < 24)
    $display("TRACE cyc=%0d AW=%b/%b W=%b/%b psel=%b pen=%b pready=%b B=%b/%b AR=%b/%b R=%b/%b wst=%0d ast=%0d",
             cyc, awvalid, awready, wvalid, wready, psel, penable, |(pready_i & psel), bvalid, bready,
             arvalid, arready, rvalid, rready, dut.w_state, dut.a_state);
  reg done = 0;
  integer cyc = 0;
  always @(posedge clk) if (rst_n) cyc = cyc + 1;

  initial begin
    if (!$value$plusargs("seed=%d", seed)) seed = 1;
    seed_in = seed;
    repeat (4) @(posedge clk);
    rst_n <= 1;
    repeat (3) @(posedge clk);
    case (TEST)
      0: for (s = 0; s < 4; s = s + 1) wr_rd_back(s, BASE + s * 4096 + 16, 0, 1, 0);                      // smoke
      1: for (i = 0; i < NTXN; i = i + 1) begin                                                          // incr
           s = {$random(seed)} % 4;  l = {$random(seed)} % 8;
           wr_rd_back({$random(seed)} % 16, slave_addr(s, l, 1), l, 1, 0);
         end
      2: for (i = 0; i < NTXN; i = i + 1) begin                                                          // fixed
           s = {$random(seed)} % 4;  l = 1 + {$random(seed)} % 7;
           wr_rd_back(i % 16, slave_addr(s, l, 0), l, 0, 0);
         end
      3: for (i = 0; i < NTXN; i = i + 1) begin                                                          // wrap
           s = {$random(seed)} % 4;  idx = {$random(seed)} % 4;  l = (idx == 0) ? 1 : (idx == 1) ? 3 : (idx == 2) ? 7 : 15;
           ad = slave_addr(s, l, 2);
           wr_rd_back(i % 16, ad, l, 2, 0);
           win = ((ad - BASE) / ((l + 1) * 4)) * ((l + 1) * 4) + BASE;           // INCR read of the whole window
           do_read(i % 16, win, l, 3'd2, 1);
         end
      4: for (i = 0; i < NTXN; i = i + 1) begin                                                          // wstrb
           s = {$random(seed)} % 4;  l = {$random(seed)} % 4;
           wr_rd_back(i % 16, slave_addr(s, l, 1), l, 1, 1);
         end
      5: begin                                                                                           // slave error
           err_en = 1;  err_lo = BASE + 32'h1040;  err_hi = BASE + 32'h104F;
           wr_rd_back(1, BASE + 32'h1038, 7, 1, 0);       // beats 2..5 hit the error window, beats 6,7 are fine
           wr_rd_back(2, BASE + 32'h1040, 0, 1, 0);       // single beat error
           wr_rd_back(3, BASE + 32'h1030, 7, 1, 0);       // error window reaches the last beat
           for (i = 0; i < NTXN; i = i + 1) begin
             l = {$random(seed)} % 8;
             wr_rd_back(i % 16, BASE + 32'h1000 + (({$random(seed)} % (64 - l)) * 4), l, 1, 0);
           end
         end
      6: begin                                                                                           // decode errors + map edges
           do_write(0, BASE - 4, 0, 2, 1, 0);          do_read(0, BASE - 4, 0, 2, 1);
           do_write(1, BASE - 32'h100, 0, 2, 1, 0);    do_read(1, BASE - 32'h100, 0, 2, 1);
           do_write(2, BASE + 32'h4000, 0, 2, 1, 0);   do_read(2, BASE + 32'h4000, 0, 2, 1);
           do_write(3, 32'h0000_0000, 0, 2, 1, 0);     do_read(3, 32'hFFFF_FFFC, 0, 2, 1);
           for (s = 0; s < 4; s = s + 1) begin
             wr_rd_back(s, BASE + s * 4096, 0, 1, 0);               // first word of every slave
             wr_rd_back(s, BASE + s * 4096 + 32'hFFC, 0, 1, 0);     // last word of every slave
           end
           wr_rd_back(5, BASE + 32'h3FF0, 3, 1, 0);                 // burst ending on the last word of the map
         end
      7: begin                                                                                           // unsupported attributes
           do_write(1, BASE + 32'h100, 0, 3'd0, 1, 0);  do_read(1, BASE + 32'h100, 0, 3'd0, 1);
           do_write(2, BASE + 32'h100, 3, 3'd1, 1, 0);  do_read(2, BASE + 32'h100, 3, 3'd1, 1);
           do_write(3, BASE + 32'h100, 1, 3'd3, 1, 0);  do_read(3, BASE + 32'h100, 1, 3'd3, 1);
           do_write(4, BASE + 32'h100, 16, 3'd2, 1, 0); do_read(4, BASE + 32'h100, 16, 3'd2, 1);
           do_write(5, BASE + 32'h100, 255, 3'd2, 1, 0); do_read(5, BASE + 32'h100, 255, 3'd2, 1);
           do_write(6, BASE + 32'h101, 0, 3'd2, 1, 0);  do_read(6, BASE + 32'h102, 3, 3'd2, 1);
           do_write(7, BASE + 32'h100, 2, 3'd2, 2, 0);  do_read(7, BASE + 32'h100, 4, 3'd2, 2);
           do_write(8, BASE + 32'h100, 3, 3'd2, 3, 0);  do_read(8, BASE + 32'h100, 3, 3'd2, 3);
           wr_rd_back(9, BASE + 32'h200, 3, 1, 0);                                  // legal traffic still works afterwards
         end
      8: for (i = 0; i < NTXN; i = i + 1) begin                                                          // long bursts (9..16 beats)
           s = {$random(seed)} % 4;  l = 8 + {$random(seed)} % 8;
           wr_rd_back(i % 16, slave_addr(s, l, 1), l, 1, 0);
         end
      9: begin                                                                                           // APB wait states 0..12
           wait_min = 0;  wait_max = 12;
           for (i = 0; i < NTXN; i = i + 1) begin
             s = {$random(seed)} % 4;  l = {$random(seed)} % 4;
             wr_rd_back(i % 16, slave_addr(s, l, 1), l, 1, 0);
           end
         end
      10: begin                                                                                          // concurrent read and write streams
            fork
              begin : wthr
                integer a1, s1, l1;
                for (a1 = 0; a1 < NTXN; a1 = a1 + 1) begin
                  s1 = {$random(seed)} % 2;  l1 = {$random(seed)} % 8;
                  do_write(a1 % 16, slave_addr(s1, l1, 1), l1, 3'd2, 1, 0);
                end
              end
              begin : rthr
                integer a2, s2, l2;
                for (a2 = 0; a2 < NTXN; a2 = a2 + 1) begin
                  s2 = 2 + {$random(seed)} % 2;  l2 = {$random(seed)} % 8;
                  do_read(a2 % 16, slave_addr(s2, l2, 1), l2, 3'd2, 1);
                end
              end
            join
          end
      11: begin                                                                                          // channel back-pressure
            for (i = 0; i < NTXN; i = i + 1) begin
              aw_dly = {$random(seed)} % 5;  w_gap = {$random(seed)} % 4;  b_dly = {$random(seed)} % 6;  r_dly = {$random(seed)} % 6;
              s = {$random(seed)} % 4;  bt = {$random(seed)} % 2;  l = {$random(seed)} % 8;
              wr_rd_back(i % 16, slave_addr(s, l, bt), l, bt, 0);
            end
          end
      12: begin                                                                                          // transaction IDs
            for (i = 0; i < 16; i = i + 1) wr_rd_back(i, slave_addr(i % 4, 3, 1), 3, 1, 0);
            for (i = 0; i < NTXN; i = i + 1) wr_rd_back({$random(seed)} % 16, slave_addr({$random(seed)} % 4, 2, 1), 2, 1, 0);
          end
      13: begin                                                                                          // random mix
            wait_min = 0;  wait_max = 12;  err_en = 1;  err_lo = BASE + 32'h2000;  err_hi = BASE + 32'h20FF;
            for (i = 0; i < NTXN * 3; i = i + 1) begin
              aw_dly = {$random(seed)} % 3;  w_gap = {$random(seed)} % 3;  b_dly = {$random(seed)} % 3;  r_dly = {$random(seed)} % 3;
              s = {$random(seed)} % 4;  bt = {$random(seed)} % 3;
              l = {$random(seed)} % 16;
              if (bt == 2) l = (l < 4) ? 1 : (l < 8) ? 3 : (l < 12) ? 7 : 15;
              if (bt == 0 && l > 7) l = l - 8;
              if (({$random(seed)} % 20) == 0) do_write(i % 16, BASE + 32'h4000 + (i * 4), 0, 3'd2, 1, 0);          // decode error
              else if (({$random(seed)} % 20) == 0) do_read(i % 16, BASE + 32'h104, 3, 3'd1, 1);                   // unsupported size
              else wr_rd_back(i % 16, (s == 2 && ({$random(seed)} % 3) == 0) ? BASE + 32'h2000 + (({$random(seed)} % 48) * 4)
                                                               : slave_addr(s, l, bt), l, bt, 1);
            end
          end
      default: report("unknown TEST");
    endcase
    repeat (30) @(posedge clk);
    if (xw_h != xw_t) report($sformatf("APB_MISSING %0d expected APB writes never happened", xw_t - xw_h));
    if (xr_h != xr_t) report($sformatf("APB_MISSING %0d expected APB reads never happened", xr_t - xr_h));
    done = 1;
    $display("RESULT TEST=%0d seed=%0d txns=%0d errors=%0d cycles=%0d first_err=[%0s] %0s",
             TEST, seed_in, txns, errors, cyc, first_err, pass_str(errors));
    $finish;
  end

  function string hang_msg(input string f);
    if (f == "") hang_msg = "TIMEOUT: no progress (hang)"; else hang_msg = f;
  endfunction
  always @(posedge clk) if (cyc > MAXCYC && !done) begin
    done = 1;
    $display("RESULT TEST=%0d seed=%0d txns=%0d errors=%0d cycles=%0d first_err=[%0s] FAIL",
             TEST, seed_in, txns, errors + 1, cyc, hang_msg(first_err));
    $finish;
  end
endmodule
