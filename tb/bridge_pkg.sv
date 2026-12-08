`timescale 1ns/1ps
package bridge_pkg;
  import uvm_pkg::*;
  `include "uvm_macros.svh"

  `uvm_analysis_imp_decl(_axi)
  `uvm_analysis_imp_decl(_apb)

  localparam bit [31:0] BASE = 32'h4000_0000;
  localparam bit [1:0]  RESP_OKAY = 2'b00, RESP_SLVERR = 2'b10, RESP_DECERR = 2'b11;

  //==========================================================================
  // Reference functions (independent of the RTL)
  //==========================================================================
  class bridge_ref;
    static function bit [31:0] init_val(int unsigned k);
      return (k * 32'h0101_0101) ^ 32'h5A5A_5A5A;
    endfunction
    static function bit in_map(bit [31:0] a);
      return (a >= BASE) && (a < BASE + 32'h4000);
    endfunction
    static function bit exp_bad(bit [2:0] size, bit [7:0] len, bit [1:0] burst, bit [31:0] a);
      return (size != 3'd2) || (len > 8'd15) || (a[1:0] != 2'b00) || (burst == 2'b11) ||
             (burst == 2'b10 && !(len == 8'd1 || len == 8'd3 || len == 8'd7 || len == 8'd15));
    endfunction
    static function bit [31:0] next_addr(bit [31:0] a, bit [7:0] len, bit [1:0] burst);
      bit [31:0] ws, lo, n;
      ws = (len + 1) * 4;
      lo = (a / ws) * ws;
      case (burst)
        2'b00:   return a;
        2'b01:   return a + 4;
        default: begin
          n = a + 4;
          if (n >= lo + ws) n = lo;
          return n;
        end
      endcase
    endfunction
  endclass

  //==========================================================================
  // Environment configuration
  //==========================================================================
  class bridge_cfg extends uvm_object;
    `uvm_object_utils(bridge_cfg)
    int unsigned wait_min = 0;            // APB wait states per transfer
    int unsigned wait_max = 2;
    bit          err_en   = 0;            // APB slaves return PSLVERR inside [err_lo:err_hi]
    bit [31:0]   err_lo   = 0;
    bit [31:0]   err_hi   = 0;
    function new(string name = "bridge_cfg"); super.new(name); endfunction
  endclass

  //==========================================================================
  // Transactions
  //==========================================================================
  class axi_item extends uvm_sequence_item;
    rand bit            wr;
    rand bit [3:0]      id;
    rand bit [31:0]     addr;
    rand bit [7:0]      len;
    rand bit [2:0]      size;
    rand bit [1:0]      burst;
    rand bit [2:0]      prot;
    rand bit [31:0]     data[];
    rand bit [3:0]      strb[];
    rand int unsigned   aw_dly, w_gap, b_dly, r_dly;
    // knobs
    bit                 legal_only = 1;
    bit                 full_strb  = 1;
    int unsigned        dly_max    = 0;
    // observed
    bit [3:0]           bid;
    bit [1:0]           bresp;
    bit [1:0]           rresp[$];
    bit [31:0]          rdata[$];
    bit                 rlast[$];
    bit [3:0]           rid_q[$];

    constraint c_arr    { data.size() == len + 1; strb.size() == len + 1; }
    constraint c_legal  { legal_only -> (size == 3'd2 && len <= 8'd15 && addr[1:0] == 2'b00 && burst != 2'b11 &&
                                         (burst != 2'b10 || len inside {8'd1, 8'd3, 8'd7, 8'd15})); }
    constraint c_4k     { (legal_only && burst == 2'b01) -> (addr[11:0] + ((len + 1) << 2) <= 13'h1000); }
    constraint c_strb   { full_strb -> foreach (strb[i]) strb[i] == 4'hF; }
    constraint c_delays { aw_dly <= dly_max; w_gap <= dly_max; b_dly <= dly_max; r_dly <= dly_max; }
    constraint c_order  { solve len before data; solve len before strb; }

    `uvm_object_utils_begin(axi_item)
      `uvm_field_int(wr,    UVM_ALL_ON)
      `uvm_field_int(id,    UVM_ALL_ON)
      `uvm_field_int(addr,  UVM_ALL_ON | UVM_HEX)
      `uvm_field_int(len,   UVM_ALL_ON)
      `uvm_field_int(size,  UVM_ALL_ON)
      `uvm_field_int(burst, UVM_ALL_ON)
    `uvm_object_utils_end

    function new(string name = "axi_item"); super.new(name); endfunction

    function string convert2string();
      return $sformatf("%s id=%0d addr=0x%08h len=%0d size=%0d burst=%0d", wr ? "WR" : "RD", id, addr, len, size, burst);
    endfunction
  endclass

  class apb_item extends uvm_object;
    int          idx;
    bit [31:0]   addr, wdata, rdata;
    bit [3:0]    strb;
    bit [2:0]    prot;
    bit          write, slverr;
    int unsigned waits;
    `uvm_object_utils(apb_item)
    function new(string name = "apb_item"); super.new(name); endfunction
    function string convert2string();
      return $sformatf("APB%0d %s addr=0x%08h wdata=0x%08h strb=%b rdata=0x%08h slverr=%0b waits=%0d",
                       idx, write ? "WR" : "RD", addr, wdata, strb, rdata, slverr, waits);
    endfunction
  endclass

  //==========================================================================
  // AXI master agent: separate write and read drivers (reads and writes overlap)
  //==========================================================================
  typedef uvm_sequencer #(axi_item) axi_sequencer;

  class axi_wr_driver extends uvm_driver #(axi_item);
    `uvm_component_utils(axi_wr_driver)
    virtual axi_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axi_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", {"vif not set for ", get_full_name()})
    endfunction

    task run_phase(uvm_phase phase);
      vif.mst_cb.awvalid <= 1'b0;  vif.mst_cb.wvalid <= 1'b0;  vif.mst_cb.bready <= 1'b0;
      wait (vif.rst_n === 1'b1);
      @(vif.mst_cb);
      forever begin
        seq_item_port.get_next_item(req);
        drive_write(req);
        seq_item_port.item_done();
      end
    endtask

    task drive_write(axi_item t);
      repeat (t.aw_dly) @(vif.mst_cb);
      vif.mst_cb.awid <= t.id;     vif.mst_cb.awaddr <= t.addr;   vif.mst_cb.awlen <= t.len;
      vif.mst_cb.awsize <= t.size; vif.mst_cb.awburst <= t.burst; vif.mst_cb.awprot <= t.prot;
      vif.mst_cb.awvalid <= 1'b1;
      do @(vif.mst_cb); while (!vif.mst_cb.awready);
      vif.mst_cb.awvalid <= 1'b0;
      for (int k = 0; k <= t.len; k++) begin
        if (t.w_gap > 0) repeat ($urandom_range(t.w_gap, 0)) @(vif.mst_cb);
        vif.mst_cb.wdata <= t.data[k];  vif.mst_cb.wstrb <= t.strb[k];
        vif.mst_cb.wlast <= (k == t.len);  vif.mst_cb.wvalid <= 1'b1;
        do @(vif.mst_cb); while (!vif.mst_cb.wready);
        vif.mst_cb.wvalid <= 1'b0;  vif.mst_cb.wlast <= 1'b0;
      end
      do @(vif.mst_cb); while (!vif.mst_cb.bvalid);
      repeat (t.b_dly) @(vif.mst_cb);
      vif.mst_cb.bready <= 1'b1;
      @(vif.mst_cb);
      t.bid   = vif.mst_cb.bid;
      t.bresp = vif.mst_cb.bresp;
      vif.mst_cb.bready <= 1'b0;
    endtask
  endclass

  class axi_rd_driver extends uvm_driver #(axi_item);
    `uvm_component_utils(axi_rd_driver)
    virtual axi_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axi_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", {"vif not set for ", get_full_name()})
    endfunction

    task run_phase(uvm_phase phase);
      vif.mst_cb.arvalid <= 1'b0;  vif.mst_cb.rready <= 1'b0;
      wait (vif.rst_n === 1'b1);
      @(vif.mst_cb);
      forever begin
        seq_item_port.get_next_item(req);
        drive_read(req);
        seq_item_port.item_done();
      end
    endtask

    task drive_read(axi_item t);
      repeat (t.aw_dly) @(vif.mst_cb);
      vif.mst_cb.arid <= t.id;     vif.mst_cb.araddr <= t.addr;   vif.mst_cb.arlen <= t.len;
      vif.mst_cb.arsize <= t.size; vif.mst_cb.arburst <= t.burst; vif.mst_cb.arprot <= t.prot;
      vif.mst_cb.arvalid <= 1'b1;
      do @(vif.mst_cb); while (!vif.mst_cb.arready);
      vif.mst_cb.arvalid <= 1'b0;
      for (int k = 0; k <= t.len; k++) begin
        do @(vif.mst_cb); while (!vif.mst_cb.rvalid);
        if (t.r_dly > 0) repeat ($urandom_range(t.r_dly, 0)) @(vif.mst_cb);
        vif.mst_cb.rready <= 1'b1;
        @(vif.mst_cb);
        vif.mst_cb.rready <= 1'b0;
      end
    endtask
  endclass

  class axi_monitor extends uvm_monitor;
    `uvm_component_utils(axi_monitor)
    virtual axi_if vif;
    uvm_analysis_port #(axi_item) ap;
    axi_item   aw_q[$], ar_q[$];
    bit [31:0] wd_q[$];
    bit [3:0]  ws_q[$];
    axi_item   rd_cur;

    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      ap = new("ap", this);
      if (!uvm_config_db#(virtual axi_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", {"vif not set for ", get_full_name()})
    endfunction

    task run_phase(uvm_phase phase);
      forever begin
        @(vif.mon_cb);
        if (!vif.rst_n) continue;

        if (vif.mon_cb.awvalid && vif.mon_cb.awready) begin
          axi_item t = axi_item::type_id::create("aw");
          t.wr = 1;  t.id = vif.mon_cb.awid;  t.addr = vif.mon_cb.awaddr;  t.len = vif.mon_cb.awlen;
          t.size = vif.mon_cb.awsize;  t.burst = vif.mon_cb.awburst;  t.prot = vif.mon_cb.awprot;
          aw_q.push_back(t);
        end
        if (vif.mon_cb.wvalid && vif.mon_cb.wready) begin
          wd_q.push_back(vif.mon_cb.wdata);
          ws_q.push_back(vif.mon_cb.wstrb);
        end
        if (vif.mon_cb.bvalid && vif.mon_cb.bready) begin
          if (aw_q.size() == 0) `uvm_error("MON_B", "write response without a write address")
          else begin
            axi_item t = aw_q.pop_front();
            t.data = new[t.len + 1];
            t.strb = new[t.len + 1];
            for (int k = 0; k <= t.len; k++) begin
              if (wd_q.size() > 0) begin t.data[k] = wd_q.pop_front();  t.strb[k] = ws_q.pop_front(); end
              else `uvm_error("MON_W", "fewer write data beats than awlen + 1")
            end
            t.bid   = vif.mon_cb.bid;
            t.bresp = vif.mon_cb.bresp;
            ap.write(t);
          end
        end

        if (vif.mon_cb.arvalid && vif.mon_cb.arready) begin
          axi_item t = axi_item::type_id::create("ar");
          t.wr = 0;  t.id = vif.mon_cb.arid;  t.addr = vif.mon_cb.araddr;  t.len = vif.mon_cb.arlen;
          t.size = vif.mon_cb.arsize;  t.burst = vif.mon_cb.arburst;  t.prot = vif.mon_cb.arprot;
          ar_q.push_back(t);
        end
        if (vif.mon_cb.rvalid && vif.mon_cb.rready) begin
          if (rd_cur == null) begin
            if (ar_q.size() == 0) `uvm_error("MON_R", "read data without a read address")
            else rd_cur = ar_q.pop_front();
          end
          if (rd_cur != null) begin
            rd_cur.rdata.push_back(vif.mon_cb.rdata);
            rd_cur.rresp.push_back(vif.mon_cb.rresp);
            rd_cur.rlast.push_back(vif.mon_cb.rlast);
            rd_cur.rid_q.push_back(vif.mon_cb.rid);
            if (rd_cur.rdata.size() == rd_cur.len + 1) begin
              ap.write(rd_cur);
              rd_cur = null;
            end
          end
        end
      end
    endtask
  endclass

  class axi_agent extends uvm_agent;
    `uvm_component_utils(axi_agent)
    axi_sequencer  wr_sqr, rd_sqr;
    axi_wr_driver  wr_drv;
    axi_rd_driver  rd_drv;
    axi_monitor    mon;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      mon = axi_monitor::type_id::create("mon", this);
      if (get_is_active() == UVM_ACTIVE) begin
        wr_sqr = axi_sequencer::type_id::create("wr_sqr", this);
        rd_sqr = axi_sequencer::type_id::create("rd_sqr", this);
        wr_drv = axi_wr_driver::type_id::create("wr_drv", this);
        rd_drv = axi_rd_driver::type_id::create("rd_drv", this);
      end
    endfunction
    function void connect_phase(uvm_phase phase);
      super.connect_phase(phase);
      if (get_is_active() == UVM_ACTIVE) begin
        wr_drv.seq_item_port.connect(wr_sqr.seq_item_export);
        rd_drv.seq_item_port.connect(rd_sqr.seq_item_export);
      end
    endfunction
  endclass

  //==========================================================================
  // APB slave agent: reactive memory-backed slave (wait states, error window) + monitor
  //==========================================================================
  class apb_slave extends uvm_component;
    `uvm_component_utils(apb_slave)
    virtual apb_if vif;
    bridge_cfg     cfg;
    bit [31:0]     mem[bit [31:0]];                // word address -> data

    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual apb_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", {"vif not set for ", get_full_name()})
      if (!uvm_config_db#(bridge_cfg)::get(this, "", "cfg", cfg))
        `uvm_fatal("NOCFG", {"cfg not set for ", get_full_name()})
    endfunction

    function bit [31:0] rd_word(bit [31:0] a);
      return mem.exists(a) ? mem[a] : bridge_ref::init_val((a - BASE) >> 2);
    endfunction

    task run_phase(uvm_phase phase);
      bit [31:0]   addr, rd, cur;
      bit          wr, err;
      int unsigned n;
      vif.slv_cb.pready <= 1'b0;  vif.slv_cb.pslverr <= 1'b0;  vif.slv_cb.prdata <= 32'hDEAD_BEEF;
      wait (vif.rst_n === 1'b1);
      forever begin
        @(vif.slv_cb);
        if (vif.slv_cb.psel && !vif.slv_cb.penable) begin       // setup phase has just ended
          addr = vif.slv_cb.paddr & ~32'h3;
          wr   = vif.slv_cb.pwrite;
          n    = (cfg.wait_max > cfg.wait_min) ? $urandom_range(cfg.wait_max, cfg.wait_min) : cfg.wait_min;
          err  = cfg.err_en && (vif.slv_cb.paddr >= cfg.err_lo) && (vif.slv_cb.paddr <= cfg.err_hi);
          rd   = rd_word(addr);
          repeat (n) @(vif.slv_cb);                              // wait states: pready stays low
          vif.slv_cb.pready  <= 1'b1;
          vif.slv_cb.pslverr <= err;
          vif.slv_cb.prdata  <= wr ? 32'h0 : rd;
          @(vif.slv_cb);                                         // the transfer completes on this edge
          if (wr && !err) begin
            cur = rd;
            if (vif.slv_cb.pstrb[0]) cur[7:0]   = vif.slv_cb.pwdata[7:0];
            if (vif.slv_cb.pstrb[1]) cur[15:8]  = vif.slv_cb.pwdata[15:8];
            if (vif.slv_cb.pstrb[2]) cur[23:16] = vif.slv_cb.pwdata[23:16];
            if (vif.slv_cb.pstrb[3]) cur[31:24] = vif.slv_cb.pwdata[31:24];
            mem[addr] = cur;
          end
          vif.slv_cb.pready <= 1'b0;  vif.slv_cb.pslverr <= 1'b0;  vif.slv_cb.prdata <= 32'hDEAD_BEEF;
        end
      end
    endtask
  endclass

  class apb_monitor extends uvm_monitor;
    `uvm_component_utils(apb_monitor)
    virtual apb_if vif;
    int            idx;
    uvm_analysis_port #(apb_item) ap;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      ap = new("ap", this);
      if (!uvm_config_db#(virtual apb_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", {"vif not set for ", get_full_name()})
      void'(uvm_config_db#(int)::get(this, "", "idx", idx));
    endfunction
    task run_phase(uvm_phase phase);
      int unsigned waits = 0;
      forever begin
        @(vif.mon_cb);
        if (!vif.rst_n) continue;
        if (vif.mon_cb.psel && vif.mon_cb.penable) begin
          if (vif.mon_cb.pready) begin
            apb_item t = apb_item::type_id::create("t");
            t.idx = idx;  t.addr = vif.mon_cb.paddr;  t.write = vif.mon_cb.pwrite;
            t.wdata = vif.mon_cb.pwdata;  t.strb = vif.mon_cb.pstrb;  t.prot = vif.mon_cb.pprot;
            t.rdata = vif.mon_cb.prdata;  t.slverr = vif.mon_cb.pslverr;  t.waits = waits;
            ap.write(t);
            waits = 0;
          end else waits++;
        end
      end
    endtask
  endclass

  class apb_agent extends uvm_agent;
    `uvm_component_utils(apb_agent)
    apb_slave   slave;
    apb_monitor mon;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      mon   = apb_monitor::type_id::create("mon", this);
      slave = apb_slave::type_id::create("slave", this);
    endfunction
  endclass

  //==========================================================================
  // Scoreboard: predicts the APB transfers and the AXI responses from each AXI transaction
  //==========================================================================
  class bridge_sb extends uvm_scoreboard;
    `uvm_component_utils(bridge_sb)
    uvm_analysis_imp_axi #(axi_item, bridge_sb) axi_imp;
    uvm_analysis_imp_apb #(apb_item, bridge_sb) apb_imp;
    apb_item     apb_wq[$], apb_rq[$];
    bit [31:0]   shadow[bit [31:0]];
    int unsigned n_wr, n_rd, n_beats, n_err;

    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      axi_imp = new("axi_imp", this);
      apb_imp = new("apb_imp", this);
    endfunction

    function bit [31:0] sh_get(bit [31:0] a);
      return shadow.exists(a) ? shadow[a] : bridge_ref::init_val((a - BASE) >> 2);
    endfunction

    function void err(string id, string msg);
      n_err++;
      `uvm_error(id, msg)
    endfunction

    function void write_apb(apb_item t);
      if (t.write) apb_wq.push_back(t);
      else         apb_rq.push_back(t);
    endfunction

    function void write_axi(axi_item t);
      if (t.wr) check_write(t);
      else      check_read(t);
    endfunction

    function void check_write(axi_item t);
      bit        bad   = bridge_ref::exp_bad(t.size, t.len, t.burst, t.addr);
      bit [1:0]  exp_b = RESP_OKAY;
      bit [1:0]  r;
      bit [31:0] a     = t.addr;
      bit [31:0] cur;
      apb_item   ai;
      n_wr++;
      for (int k = 0; k <= t.len; k++) begin
        n_beats++;
        r = RESP_OKAY;
        if (bad) r = RESP_SLVERR;
        else if (!bridge_ref::in_map(a)) r = RESP_DECERR;
        else if (apb_wq.size() == 0) err("SB_APB_MISSING", $sformatf("no APB write for beat %0d addr=0x%08h (%s)", k, a, t.convert2string()));
        else begin
          ai = apb_wq.pop_front();
          if (ai.addr  !== a)         err("SB_APB_ADDR",  $sformatf("beat %0d exp=0x%08h act=0x%08h (%s)", k, a, ai.addr, t.convert2string()));
          if (ai.wdata !== t.data[k]) err("SB_APB_WDATA", $sformatf("beat %0d addr=0x%08h exp=0x%08h act=0x%08h", k, a, t.data[k], ai.wdata));
          if (ai.strb  !== t.strb[k]) err("SB_APB_STRB",  $sformatf("beat %0d addr=0x%08h exp=%b act=%b", k, a, t.strb[k], ai.strb));
          if (ai.prot  !== t.prot)    err("SB_APB_PROT",  $sformatf("beat %0d exp=%0d act=%0d", k, t.prot, ai.prot));
          r = ai.slverr ? RESP_SLVERR : RESP_OKAY;
          if (r == RESP_OKAY) begin
            cur = sh_get(a & ~32'h3);
            if (t.strb[k][0]) cur[7:0]   = t.data[k][7:0];
            if (t.strb[k][1]) cur[15:8]  = t.data[k][15:8];
            if (t.strb[k][2]) cur[23:16] = t.data[k][23:16];
            if (t.strb[k][3]) cur[31:24] = t.data[k][31:24];
            shadow[a & ~32'h3] = cur;
          end
        end
        if (exp_b == RESP_OKAY) exp_b = r;               // first error wins
        if (!bad) a = bridge_ref::next_addr(a, t.len, t.burst);
      end
      if (t.bid   !== t.id) err("SB_BID",   $sformatf("exp=%0d act=%0d (%s)", t.id, t.bid, t.convert2string()));
      if (t.bresp !== exp_b) err("SB_BRESP", $sformatf("exp=%0d act=%0d (%s)", exp_b, t.bresp, t.convert2string()));
    endfunction

    function void check_read(axi_item t);
      bit        bad = bridge_ref::exp_bad(t.size, t.len, t.burst, t.addr);
      bit [1:0]  r;
      bit [31:0] a   = t.addr;
      bit [31:0] exp_d;
      apb_item   ai;
      n_rd++;
      for (int k = 0; k <= t.len; k++) begin
        n_beats++;
        r = RESP_OKAY;  exp_d = '0;  ai = null;
        if (bad) r = RESP_SLVERR;
        else if (!bridge_ref::in_map(a)) r = RESP_DECERR;
        else if (apb_rq.size() == 0) err("SB_APB_MISSING", $sformatf("no APB read for beat %0d addr=0x%08h (%s)", k, a, t.convert2string()));
        else begin
          ai = apb_rq.pop_front();
          if (ai.addr !== a) err("SB_APB_ADDR", $sformatf("beat %0d exp=0x%08h act=0x%08h (%s)", k, a, ai.addr, t.convert2string()));
          r     = ai.slverr ? RESP_SLVERR : RESP_OKAY;
          exp_d = sh_get(a & ~32'h3);
        end
        if (t.rid_q[k] !== t.id)            err("SB_RID",   $sformatf("beat %0d exp=%0d act=%0d", k, t.id, t.rid_q[k]));
        if (t.rlast[k] !== (k == t.len))    err("SB_RLAST", $sformatf("beat %0d of %0d has rlast=%0b (%s)", k, t.len + 1, t.rlast[k], t.convert2string()));
        if (t.rresp[k] !== r)               err("SB_RRESP", $sformatf("beat %0d exp=%0d act=%0d (%s)", k, r, t.rresp[k], t.convert2string()));
        else if (r == RESP_OKAY) begin
          if (ai != null && t.rdata[k] !== ai.rdata) err("SB_RDATA_PATH", $sformatf("beat %0d addr=0x%08h APB rdata=0x%08h AXI rdata=0x%08h", k, a, ai.rdata, t.rdata[k]));
          if (t.rdata[k] !== exp_d)                  err("SB_RDATA",      $sformatf("beat %0d addr=0x%08h exp=0x%08h act=0x%08h", k, a, exp_d, t.rdata[k]));
        end
        if (!bad) a = bridge_ref::next_addr(a, t.len, t.burst);
      end
    endfunction

    function void check_phase(uvm_phase phase);
      if (apb_wq.size() != 0) `uvm_error("SB_APB_LEFTOVER", $sformatf("%0d APB writes were never matched to an AXI write", apb_wq.size()))
      if (apb_rq.size() != 0) `uvm_error("SB_APB_LEFTOVER", $sformatf("%0d APB reads were never matched to an AXI read", apb_rq.size()))
      if (n_wr + n_rd == 0) `uvm_fatal("SB_NOCMP", "no AXI transaction was checked")
    endfunction

    function void report_phase(uvm_phase phase);
      `uvm_info("SB_SUMMARY", $sformatf("writes=%0d reads=%0d beats=%0d errors=%0d", n_wr, n_rd, n_beats, n_err), UVM_NONE)
    endfunction
  endclass

  //==========================================================================
  // Functional coverage
  //==========================================================================
  class bridge_cov extends uvm_component;
    `uvm_component_utils(bridge_cov)
    uvm_analysis_imp_axi #(axi_item, bridge_cov) axi_imp;
    uvm_analysis_imp_apb #(apb_item, bridge_cov) apb_imp;

    covergroup cg_axi with function sample(bit wr, bit [1:0] burst, bit [7:0] len, bit [2:0] size,
                                           bit [1:0] resp, bit [2:0] slave, bit [3:0] id, bit [31:0] addr);
      cp_dir   : coverpoint wr    { bins rd = {0}; bins wr = {1}; }
      cp_burst : coverpoint burst { bins fixed_b = {0}; bins incr_b = {1}; bins wrap_b = {2}; bins rsvd = {3}; }
      cp_len   : coverpoint len   { bins single = {0}; bins l2_4 = {[1:3]}; bins l5_8 = {[4:7]};
                                    bins l9_16 = {[8:15]}; bins illegal_len = {[16:255]}; }
      cp_size  : coverpoint size  { bins w32 = {2}; bins other = {0, 1, [3:7]}; }
      cp_resp  : coverpoint resp  { bins okay = {0}; bins slverr = {2}; bins decerr = {3}; }
      cp_slave : coverpoint slave { bins s[] = {[0:3]}; bins outside = {4}; }
      cp_id    : coverpoint id    { bins ids[] = {[0:15]}; }
      cp_edge  : coverpoint addr  { bins map_first = {BASE}; bins map_last_word = {BASE + 32'h3FFC};
                                    bins below_map = {BASE - 4}; bins above_map = {BASE + 32'h4000};
                                    bins slave_last_word[] = {BASE + 32'hFFC, BASE + 32'h1FFC, BASE + 32'h2FFC}; }
      cp_wraplen : coverpoint len iff (burst == 2'b10) { bins w2 = {1}; bins w4 = {3}; bins w8 = {7}; bins w16 = {15}; }
      x_dir_burst  : cross cp_dir, cp_burst;
      x_burst_len  : cross cp_burst, cp_len;
      x_dir_resp   : cross cp_dir, cp_resp;
      x_dir_slave  : cross cp_dir, cp_slave;
    endgroup

    covergroup cg_strb with function sample(bit [3:0] s);
      cp_s : coverpoint s { bins full = {4'hF}; bins none = {4'h0}; bins single[] = {4'h1, 4'h2, 4'h4, 4'h8};
                            bins pairs[] = {4'h3, 4'h6, 4'hC, 4'h5, 4'hA, 4'h9}; bins triples[] = {4'h7, 4'hB, 4'hD, 4'hE}; }
    endgroup

    covergroup cg_apb with function sample(bit write, int unsigned waits, bit slverr, int idx);
      cp_w    : coverpoint write   { bins rd = {0}; bins wr = {1}; }
      cp_wait : coverpoint waits   { bins w0 = {0}; bins w1 = {1}; bins w2_4 = {[2:4]}; bins w5_7 = {[5:7]};
                                     bins w8_12 = {[8:12]}; bins w13_up = {[13:$]}; }
      cp_err  : coverpoint slverr;
      cp_idx  : coverpoint idx     { bins s[] = {[0:3]}; }
      x_w_wait : cross cp_w, cp_wait;
      x_w_err  : cross cp_w, cp_err;
    endgroup

    function new(string name, uvm_component parent);
      super.new(name, parent);
      cg_axi = new();  cg_strb = new();  cg_apb = new();
    endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      axi_imp = new("axi_imp", this);
      apb_imp = new("apb_imp", this);
    endfunction

    function void write_axi(axi_item t);
      bit [1:0] resp = RESP_OKAY;
      bit [2:0] slave = bridge_ref::in_map(t.addr) ? ((t.addr - BASE) >> 12) : 3'd4;
      if (t.wr) resp = t.bresp;
      else foreach (t.rresp[i]) if (resp == RESP_OKAY) resp = t.rresp[i];
      cg_axi.sample(t.wr, t.burst, t.len, t.size, resp, slave, t.id, t.addr);
      if (t.wr) foreach (t.strb[i]) cg_strb.sample(t.strb[i]);
    endfunction
    function void write_apb(apb_item t);
      cg_apb.sample(t.write, t.waits, t.slverr, t.idx);
    endfunction
  endclass

  //==========================================================================
  // Environment
  //==========================================================================
  class bridge_env extends uvm_env;
    `uvm_component_utils(bridge_env)
    axi_agent  axi;
    apb_agent  apb[4];
    bridge_sb  sb;
    bridge_cov cov;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      axi = axi_agent::type_id::create("axi", this);
      foreach (apb[i]) begin
        apb[i] = apb_agent::type_id::create($sformatf("apb%0d", i), this);
        uvm_config_db#(int)::set(this, $sformatf("apb%0d*", i), "idx", i);
      end
      sb  = bridge_sb::type_id::create("sb", this);
      cov = bridge_cov::type_id::create("cov", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      super.connect_phase(phase);
      axi.mon.ap.connect(sb.axi_imp);
      axi.mon.ap.connect(cov.axi_imp);
      foreach (apb[i]) begin
        apb[i].mon.ap.connect(sb.apb_imp);
        apb[i].mon.ap.connect(cov.apb_imp);
      end
    endfunction
  endclass

  //==========================================================================
  // Sequences
  //==========================================================================
  class axi_single_seq extends uvm_sequence #(axi_item);
    `uvm_object_utils(axi_single_seq)
    axi_item item;
    function new(string name = "axi_single_seq"); super.new(name); endfunction
    task body();
      start_item(item);
      finish_item(item);
    endtask
  endclass

  // One virtual sequence; "scenario" selects the behaviour (one scenario per test)
  class bridge_vseq extends uvm_sequence #(uvm_sequence_item);
    `uvm_object_utils(bridge_vseq)
    axi_sequencer wsqr, rsqr;
    int unsigned  scenario = 0, ntxn = 40, dly_max = 0;

    function new(string name = "bridge_vseq"); super.new(name); endfunction

    task send(axi_item t);
      axi_single_seq s = axi_single_seq::type_id::create("s");
      s.item = t;
      if (t.wr) s.start(wsqr);
      else      s.start(rsqr);
    endtask

    function axi_item mk(bit wr, bit [3:0] id, bit [31:0] addr, bit [7:0] len, bit [2:0] size,
                         bit [1:0] burst, bit full);
      axi_item t = axi_item::type_id::create("t");
      t.legal_only = 0;  t.full_strb = full;  t.dly_max = dly_max;
      if (!t.randomize() with { wr == local::wr; id == local::id; addr == local::addr;
                                len == local::len; size == local::size; burst == local::burst; })
        `uvm_fatal("RANDFAIL", "axi_item randomize failed")
      return t;
    endfunction

    function bit [31:0] slave_addr(int s, int len, int burst);
      int off = (burst == 1) ? $urandom_range(1023 - len, 0) : $urandom_range(1023, 0);
      return BASE + s * 4096 + off * 4;
    endfunction

    task wr_rd_back(bit [3:0] id, bit [31:0] addr, bit [7:0] len, bit [1:0] burst, bit full);
      send(mk(1, id, addr, len, 3'd2, burst, full));
      send(mk(0, id, addr, len, 3'd2, burst, 1));
    endtask

    task body();
      int s, l, idx;
      bit [1:0]  bt;
      bit [31:0] ad, win;
      case (scenario)
        0: for (s = 0; s < 4; s++) wr_rd_back(s, BASE + s * 4096 + 16, 0, 1, 1);                              // smoke
        1: for (int i = 0; i < ntxn; i++) begin                                                              // incr
             s = $urandom_range(3, 0);  l = $urandom_range(7, 0);
             wr_rd_back($urandom_range(15, 0), slave_addr(s, l, 1), l, 1, 1);
           end
        2: for (int i = 0; i < ntxn; i++) begin                                                              // fixed
             s = $urandom_range(3, 0);  l = $urandom_range(7, 1);
             wr_rd_back(i % 16, slave_addr(s, l, 0), l, 0, 1);
           end
        3: for (int i = 0; i < ntxn; i++) begin                                                              // wrap
             s = $urandom_range(3, 0);  idx = $urandom_range(3, 0);
             l = (idx == 0) ? 1 : (idx == 1) ? 3 : (idx == 2) ? 7 : 15;
             ad = slave_addr(s, l, 2);
             wr_rd_back(i % 16, ad, l, 2, 1);
             win = BASE + ((ad - BASE) / ((l + 1) * 4)) * ((l + 1) * 4);
             send(mk(0, i % 16, win, l, 3'd2, 2'b01, 1));                                                     // INCR read of the window
           end
        4: for (int i = 0; i < ntxn; i++) begin                                                              // write strobes
             s = $urandom_range(3, 0);  l = $urandom_range(3, 0);
             wr_rd_back(i % 16, slave_addr(s, l, 1), l, 1, 0);
           end
        5: begin                                                                                             // APB slave errors
             wr_rd_back(1, BASE + 32'h1038, 7, 1, 1);      // beats 2..5 inside the error window, beats 6,7 fine
             wr_rd_back(2, BASE + 32'h1040, 0, 1, 1);
             wr_rd_back(3, BASE + 32'h1030, 7, 1, 1);      // window reaches the last beat
             for (int i = 0; i < ntxn; i++) begin
               l = $urandom_range(7, 0);
               wr_rd_back(i % 16, BASE + 32'h1000 + $urandom_range(63 - l, 0) * 4, l, 1, 1);
             end
           end
        6: begin                                                                                             // decode errors, map edges
             send(mk(1, 0, BASE - 4,        0, 3'd2, 1, 1));  send(mk(0, 0, BASE - 4,        0, 3'd2, 1, 1));
             send(mk(1, 1, BASE - 32'h100,  0, 3'd2, 1, 1));  send(mk(0, 1, BASE - 32'h100,  0, 3'd2, 1, 1));
             send(mk(1, 2, BASE + 32'h4000, 0, 3'd2, 1, 1));  send(mk(0, 2, BASE + 32'h4000, 0, 3'd2, 1, 1));
             send(mk(1, 3, 32'h0,           0, 3'd2, 1, 1));  send(mk(0, 3, 32'hFFFF_FFFC,   0, 3'd2, 1, 1));
             for (s = 0; s < 4; s++) begin
               wr_rd_back(s, BASE + s * 4096,           0, 1, 1);        // first word of each slave
               wr_rd_back(s, BASE + s * 4096 + 32'hFFC, 0, 1, 1);        // last word of each slave
             end
             wr_rd_back(5, BASE + 32'h3FF0, 3, 1, 1);                    // burst ending on the last word of the map
           end
        7: begin                                                                                             // unsupported attributes
             send(mk(1, 1, BASE + 32'h100,   0, 3'd0, 1, 1));  send(mk(0, 1, BASE + 32'h100,   0, 3'd0, 1, 1));
             send(mk(1, 2, BASE + 32'h100,   3, 3'd1, 1, 1));  send(mk(0, 2, BASE + 32'h100,   3, 3'd1, 1, 1));
             send(mk(1, 3, BASE + 32'h100,   1, 3'd3, 1, 1));  send(mk(0, 3, BASE + 32'h100,   1, 3'd3, 1, 1));
             send(mk(1, 4, BASE + 32'h100,  16, 3'd2, 1, 1));  send(mk(0, 4, BASE + 32'h100,  16, 3'd2, 1, 1));
             send(mk(1, 5, BASE + 32'h100, 255, 3'd2, 1, 1));  send(mk(0, 5, BASE + 32'h100, 255, 3'd2, 1, 1));
             send(mk(1, 6, BASE + 32'h101,   0, 3'd2, 1, 1));  send(mk(0, 6, BASE + 32'h102,   3, 3'd2, 1, 1));
             send(mk(1, 7, BASE + 32'h100,   2, 3'd2, 2, 1));  send(mk(0, 7, BASE + 32'h100,   4, 3'd2, 2, 1));
             send(mk(1, 8, BASE + 32'h100,   3, 3'd2, 3, 1));  send(mk(0, 8, BASE + 32'h100,   3, 3'd2, 3, 1));
             wr_rd_back(9, BASE + 32'h200, 3, 1, 1);                     // legal traffic still works afterwards
           end
        8: for (int i = 0; i < ntxn; i++) begin                                                              // long bursts (9..16 beats)
             s = $urandom_range(3, 0);  l = $urandom_range(15, 8);
             wr_rd_back(i % 16, slave_addr(s, l, 1), l, 1, 1);
           end
        9: for (int i = 0; i < ntxn; i++) begin                                                              // APB wait states
             s = $urandom_range(3, 0);  l = $urandom_range(3, 0);
             wr_rd_back(i % 16, slave_addr(s, l, 1), l, 1, 1);
           end
        10: fork                                                                                             // concurrent read and write
              begin
                for (int a = 0; a < ntxn; a++) begin
                  int s1 = $urandom_range(1, 0), l1 = $urandom_range(7, 0);
                  send(mk(1, a % 16, slave_addr(s1, l1, 1), l1, 3'd2, 1, 1));
                end
              end
              begin
                for (int b = 0; b < ntxn; b++) begin
                  int s2 = $urandom_range(3, 2), l2 = $urandom_range(7, 0);
                  send(mk(0, b % 16, slave_addr(s2, l2, 1), l2, 3'd2, 1, 1));
                end
              end
            join
        11: for (int i = 0; i < ntxn; i++) begin                                                             // channel back-pressure
              s = $urandom_range(3, 0);  bt = $urandom_range(1, 0);  l = $urandom_range(7, 0);
              wr_rd_back(i % 16, slave_addr(s, l, bt), l, bt, 1);
            end
        12: begin                                                                                            // IDs
              for (int i = 0; i < 16; i++) wr_rd_back(i, slave_addr(i % 4, 3, 1), 3, 1, 1);
              for (int i = 0; i < ntxn; i++) wr_rd_back($urandom_range(15, 0), slave_addr($urandom_range(3, 0), 2, 1), 2, 1, 1);
            end
        13: for (int i = 0; i < ntxn * 3; i++) begin                                                         // random mix
              s = $urandom_range(3, 0);  bt = $urandom_range(2, 0);  l = $urandom_range(15, 0);
              if (bt == 2) l = (l < 4) ? 1 : (l < 8) ? 3 : (l < 12) ? 7 : 15;
              if (bt == 0 && l > 7) l = l - 8;
              if ($urandom_range(19, 0) == 0)      send(mk(1, i % 16, BASE + 32'h4000 + i * 4, 0, 3'd2, 1, 1));
              else if ($urandom_range(19, 0) == 0) send(mk(0, i % 16, BASE + 32'h104, 3, 3'd1, 1, 1));
              else wr_rd_back(i % 16, (s == 2 && $urandom_range(2, 0) == 0) ? BASE + 32'h2000 + $urandom_range(47, 0) * 4
                                                                              : slave_addr(s, l, bt), l, bt, 0);
            end
        default: `uvm_fatal("SCEN", $sformatf("unknown scenario %0d", scenario))
      endcase
    endtask
  endclass

  //==========================================================================
  // Tests
  //==========================================================================
  class bridge_base_test extends uvm_test;
    `uvm_component_utils(bridge_base_test)
    bridge_env   env;
    bridge_cfg   cfg;
    int unsigned scenario = 0, ntxn = 40, dly_max = 0;

    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      cfg = bridge_cfg::type_id::create("cfg");
      configure();
      uvm_config_db#(bridge_cfg)::set(this, "env*", "cfg", cfg);
      env = bridge_env::type_id::create("env", this);
      uvm_top.set_timeout(5ms, 0);                                  // hang detector
    endfunction

    task run_phase(uvm_phase phase);
      bridge_vseq v = bridge_vseq::type_id::create("v");
      phase.raise_objection(this);
      v.wsqr = env.axi.wr_sqr;  v.rsqr = env.axi.rd_sqr;
      v.scenario = scenario;    v.ntxn = ntxn;  v.dly_max = dly_max;
      v.start(null);
      phase.phase_done.set_drain_time(this, 2us);
      phase.drop_objection(this);
    endtask
  endclass

  class bridge_smoke_test extends bridge_base_test;
    `uvm_component_utils(bridge_smoke_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 0; endfunction
  endclass
  class bridge_incr_test extends bridge_base_test;
    `uvm_component_utils(bridge_incr_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 1; endfunction
  endclass
  class bridge_fixed_test extends bridge_base_test;
    `uvm_component_utils(bridge_fixed_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 2; endfunction
  endclass
  class bridge_wrap_test extends bridge_base_test;
    `uvm_component_utils(bridge_wrap_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 3; endfunction
  endclass
  class bridge_wstrb_test extends bridge_base_test;
    `uvm_component_utils(bridge_wstrb_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 4; endfunction
  endclass
  class bridge_slave_err_test extends bridge_base_test;
    `uvm_component_utils(bridge_slave_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      scenario = 5;
      cfg.err_en = 1;  cfg.err_lo = BASE + 32'h1040;  cfg.err_hi = BASE + 32'h104F;
    endfunction
  endclass
  class bridge_decode_err_test extends bridge_base_test;
    `uvm_component_utils(bridge_decode_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 6; endfunction
  endclass
  class bridge_unsupported_test extends bridge_base_test;
    `uvm_component_utils(bridge_unsupported_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 7; endfunction
  endclass
  class bridge_long_burst_test extends bridge_base_test;
    `uvm_component_utils(bridge_long_burst_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 8; endfunction
  endclass
  class bridge_apb_wait_test extends bridge_base_test;
    `uvm_component_utils(bridge_apb_wait_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 9; cfg.wait_min = 0; cfg.wait_max = 12; endfunction
  endclass
  class bridge_concurrent_test extends bridge_base_test;
    `uvm_component_utils(bridge_concurrent_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 10; endfunction
  endclass
  class bridge_backpressure_test extends bridge_base_test;
    `uvm_component_utils(bridge_backpressure_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 11; dly_max = 5; endfunction
  endclass
  class bridge_id_test extends bridge_base_test;
    `uvm_component_utils(bridge_id_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); scenario = 12; endfunction
  endclass
  class bridge_random_test extends bridge_base_test;
    `uvm_component_utils(bridge_random_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      scenario = 13;  dly_max = 2;
      cfg.wait_min = 0;  cfg.wait_max = 12;
      cfg.err_en = 1;  cfg.err_lo = BASE + 32'h2000;  cfg.err_hi = BASE + 32'h20FF;
    endfunction
  endclass

endpackage
