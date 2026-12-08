`timescale 1ns/1ps
module tb_top;
  import uvm_pkg::*;
  import bridge_pkg::*;
  `include "uvm_macros.svh"

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;
  initial begin
    repeat (4) @(posedge clk);
    rst_n <= 1'b1;
  end

  axi_if axi (clk, rst_n);
  apb_if apb0 (clk, rst_n);
  apb_if apb1 (clk, rst_n);
  apb_if apb2 (clk, rst_n);
  apb_if apb3 (clk, rst_n);

  // shared APB master signals from the DUT
  wire [3:0]   w_psel;
  wire         w_penable, w_pwrite;
  wire [31:0]  w_paddr, w_pwdata;
  wire [3:0]   w_pstrb;
  wire [2:0]   w_pprot;
  wire [127:0] w_prdata = {apb3.prdata, apb2.prdata, apb1.prdata, apb0.prdata};
  wire [3:0]   w_pready = {apb3.pready, apb2.pready, apb1.pready, apb0.pready};
  wire [3:0]   w_pslverr = {apb3.pslverr, apb2.pslverr, apb1.pslverr, apb0.pslverr};

  axi2apb_bridge dut (
    .clk(clk), .rst_n(rst_n),
    .awid(axi.awid), .awaddr(axi.awaddr), .awlen(axi.awlen), .awsize(axi.awsize),
    .awburst(axi.awburst), .awprot(axi.awprot), .awvalid(axi.awvalid), .awready(axi.awready),
    .wdata(axi.wdata), .wstrb(axi.wstrb), .wlast(axi.wlast), .wvalid(axi.wvalid), .wready(axi.wready),
    .bid(axi.bid), .bresp(axi.bresp), .bvalid(axi.bvalid), .bready(axi.bready),
    .arid(axi.arid), .araddr(axi.araddr), .arlen(axi.arlen), .arsize(axi.arsize),
    .arburst(axi.arburst), .arprot(axi.arprot), .arvalid(axi.arvalid), .arready(axi.arready),
    .rid(axi.rid), .rdata(axi.rdata), .rresp(axi.rresp), .rlast(axi.rlast),
    .rvalid(axi.rvalid), .rready(axi.rready),
    .psel(w_psel), .penable(w_penable), .pwrite(w_pwrite), .paddr(w_paddr),
    .pwdata(w_pwdata), .pstrb(w_pstrb), .pprot(w_pprot),
    .prdata_i(w_prdata), .pready_i(w_pready), .pslverr_i(w_pslverr));

  // fan the shared signals out to the four slave interfaces
  assign apb0.psel = w_psel[0];  assign apb1.psel = w_psel[1];
  assign apb2.psel = w_psel[2];  assign apb3.psel = w_psel[3];
  assign apb0.penable = w_penable;  assign apb1.penable = w_penable;
  assign apb2.penable = w_penable;  assign apb3.penable = w_penable;
  assign apb0.pwrite = w_pwrite;    assign apb1.pwrite = w_pwrite;
  assign apb2.pwrite = w_pwrite;    assign apb3.pwrite = w_pwrite;
  assign apb0.paddr = w_paddr;      assign apb1.paddr = w_paddr;
  assign apb2.paddr = w_paddr;      assign apb3.paddr = w_paddr;
  assign apb0.pwdata = w_pwdata;    assign apb1.pwdata = w_pwdata;
  assign apb2.pwdata = w_pwdata;    assign apb3.pwdata = w_pwdata;
  assign apb0.pstrb = w_pstrb;      assign apb1.pstrb = w_pstrb;
  assign apb2.pstrb = w_pstrb;      assign apb3.pstrb = w_pstrb;
  assign apb0.pprot = w_pprot;      assign apb1.pprot = w_pprot;
  assign apb2.pprot = w_pprot;      assign apb3.pprot = w_pprot;

  // only one slave may be selected at a time
  a_psel_onehot0 : assert property (@(posedge clk) disable iff (!rst_n) $onehot0(w_psel));

  initial begin
    uvm_config_db#(virtual axi_if)::set(null, "uvm_test_top.env.axi*",  "vif", axi);
    uvm_config_db#(virtual apb_if)::set(null, "uvm_test_top.env.apb0*", "vif", apb0);
    uvm_config_db#(virtual apb_if)::set(null, "uvm_test_top.env.apb1*", "vif", apb1);
    uvm_config_db#(virtual apb_if)::set(null, "uvm_test_top.env.apb2*", "vif", apb2);
    uvm_config_db#(virtual apb_if)::set(null, "uvm_test_top.env.apb3*", "vif", apb3);
    run_test();
  end
endmodule
