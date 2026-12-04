source helpers.tcl
set_thread_count 1
read_lef ./asap7/asap7_tech_1x_201209.lef
read_lef ./SingleBit/asap7sc7p5t_28_L_1x_220121a.lef
read_liberty ./SingleBit/asap7sc7p5t_SEQ_LVT_TT_nldm_220123.lib
read_verilog ./clock_aware01.v
link_design clk_test
initialize_floorplan -die_area {0 0 5 5} -core_area {0.54 0.54 4.32 4.32} \
  -site asap7sc7p5t
source ./asap7/asap7.tracks.tcl
foreach {pin x y} {a 0 1 b 0 2 c 0 3 clk_a 0 4 clk_b 5 4 clk_single 5 1 qa 5 2 qb 5 3 qc 5 0.5} {
  place_pin -pin_name $pin -layer M4 -location [list $x $y] -pin_size {0.05 0.05}
}
set fixed [[ord::get_db_block] findInst a0]
$fixed setLocation 1080 1080
$fixed setPlacementStatus FIRM
set original_location [$fixed getLocation]
tee -variable placement_log {
  global_placement -clock_aware -clock_aware_drop_clock_net \
    -clock_aware_layer_weight uniform -clock_aware_history 0.3
}
check "clock discovery" {regexp {found 2 clock nets and 4 sinks} $placement_log} 1
check "active clock term" {regexp {Clock-aware iter .* Wc=} $placement_log} 1
check "fixed clock sink" {string equal [$fixed getLocation] $original_location} 1
exit_summary
