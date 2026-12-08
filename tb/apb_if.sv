`timescale 1ns/1ps
// One APB4 slave port (the testbench is the slave). Contains the APB protocol assertions.
interface apb_if (input logic clk, input logic rst_n);
  logic        psel, penable, pwrite;
  logic [31:0] paddr, pwdata;
  logic [3:0]  pstrb;
  logic [2:0]  pprot;
  logic [31:0] prdata;
  logic        pready, pslverr;

  clocking slv_cb @(posedge clk);
    default input #1step output #1;
    input  psel, penable, pwrite, paddr, pwdata, pstrb, pprot;
    output prdata, pready, pslverr;
  endclocking

  clocking mon_cb @(posedge clk);
    default input #1step;
    input psel, penable, pwrite, paddr, pwdata, pstrb, pprot, prdata, pready, pslverr;
  endclocking

  a_setup_then_access : assert property (@(posedge clk) disable iff (!rst_n)
      psel && !penable |=> psel && penable);
  a_penable_needs_psel : assert property (@(posedge clk) disable iff (!rst_n)
      penable |-> psel);
  a_access_stable : assert property (@(posedge clk) disable iff (!rst_n)
      psel && penable && !pready |=> psel && penable && $stable(paddr) && $stable(pwrite) &&
                                     $stable(pwdata) && $stable(pstrb) && $stable(pprot));
  a_setup_one_cycle : assert property (@(posedge clk) disable iff (!rst_n)
      $rose(psel) |-> !penable);
endinterface
