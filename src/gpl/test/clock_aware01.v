module clk_test(input a, b, c, input clk_a, clk_b, clk_single, output qa, qb, qc);
  wire a1, b1;
  DFFHQNx1_ASAP7_75t_L a0 (.D(a), .CLK(clk_a), .QN(a1));
  DFFHQNx1_ASAP7_75t_L a2 (.D(a1), .CLK(clk_a), .QN(qa));
  DFFHQNx1_ASAP7_75t_L b0 (.D(b), .CLK(clk_b), .QN(b1));
  DFFHQNx1_ASAP7_75t_L b2 (.D(b1), .CLK(clk_b), .QN(qb));
  DFFHQNx1_ASAP7_75t_L c0 (.D(c), .CLK(clk_single), .QN(qc));
endmodule
