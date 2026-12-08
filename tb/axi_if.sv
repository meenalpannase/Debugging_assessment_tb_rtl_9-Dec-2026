`timescale 1ns/1ps
// AXI4 slave-side bus (the testbench is the master). Contains the AXI handshake assertions.
interface axi_if (input logic clk, input logic rst_n);
  logic [3:0]  awid;    logic [31:0] awaddr;  logic [7:0] awlen;  logic [2:0] awsize;
  logic [1:0]  awburst; logic [2:0]  awprot;  logic awvalid, awready;
  logic [31:0] wdata;   logic [3:0]  wstrb;   logic wlast, wvalid, wready;
  logic [3:0]  bid;     logic [1:0]  bresp;   logic bvalid, bready;
  logic [3:0]  arid;    logic [31:0] araddr;  logic [7:0] arlen;  logic [2:0] arsize;
  logic [1:0]  arburst; logic [2:0]  arprot;  logic arvalid, arready;
  logic [3:0]  rid;     logic [31:0] rdata;   logic [1:0] rresp;  logic rlast, rvalid, rready;

  clocking mst_cb @(posedge clk);
    default input #1step output #1;
    output awid, awaddr, awlen, awsize, awburst, awprot, awvalid;
    output wdata, wstrb, wlast, wvalid, bready;
    output arid, araddr, arlen, arsize, arburst, arprot, arvalid, rready;
    input  awready, wready, bid, bresp, bvalid, arready, rid, rdata, rresp, rlast, rvalid;
  endclocking

  clocking mon_cb @(posedge clk);
    default input #1step;
    input awid, awaddr, awlen, awsize, awburst, awprot, awvalid, awready;
    input wdata, wstrb, wlast, wvalid, wready;
    input bid, bresp, bvalid, bready;
    input arid, araddr, arlen, arsize, arburst, arprot, arvalid, arready;
    input rid, rdata, rresp, rlast, rvalid, rready;
  endclocking

  // ---- AXI handshake rules: once VALID is high, payload and VALID stay until READY
  a_aw_stable : assert property (@(posedge clk) disable iff (!rst_n)
      awvalid && !awready |=> awvalid && $stable(awid) && $stable(awaddr) && $stable(awlen) &&
                              $stable(awsize) && $stable(awburst) && $stable(awprot));
  a_w_stable  : assert property (@(posedge clk) disable iff (!rst_n)
      wvalid && !wready |=> wvalid && $stable(wdata) && $stable(wstrb) && $stable(wlast));
  a_ar_stable : assert property (@(posedge clk) disable iff (!rst_n)
      arvalid && !arready |=> arvalid && $stable(arid) && $stable(araddr) && $stable(arlen) &&
                              $stable(arsize) && $stable(arburst) && $stable(arprot));
  a_b_stable  : assert property (@(posedge clk) disable iff (!rst_n)
      bvalid && !bready |=> bvalid && $stable(bid) && $stable(bresp));
  a_r_stable  : assert property (@(posedge clk) disable iff (!rst_n)
      rvalid && !rready |=> rvalid && $stable(rid) && $stable(rdata) && $stable(rresp) && $stable(rlast));
  a_no_x_valid: assert property (@(posedge clk) disable iff (!rst_n)
      !$isunknown({awvalid, wvalid, arvalid, bvalid, rvalid, awready, wready, arready}));
endinterface
