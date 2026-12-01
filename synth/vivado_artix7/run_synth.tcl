set part_name "xc7a35tcpg236-1"
set top_module "rv32i_intermittent_top"
set report_dir "synth/vivado_artix7/reports"
file mkdir $report_dir

# Read all RTL sources
read_verilog [glob rtl/core/*.v]
read_verilog [glob rtl/nvp/*.v]
read_verilog [glob rtl/top/*.v]
read_xdc synth/vivado_artix7/constraints.xdc

# Out-of-Context Synthesis (isolates true silicon logic/BRAM/LUT area from I/O pads)
synth_design -top $top_module -part $part_name -mode out_of_context

report_utilization -hierarchical -file "$report_dir/post_synth_util_hier.rpt"
report_timing_summary -file "$report_dir/post_synth_timing.rpt"

# Full Place & Route Implementation for exact post-route Fmax and Power
opt_design
place_design
route_design

report_utilization -file "$report_dir/post_impl_util.rpt"
report_utilization -hierarchical -file "$report_dir/post_impl_util_hier.rpt"
report_timing_summary -file "$report_dir/post_impl_timing.rpt"
report_power -file "$report_dir/post_impl_power.rpt"

puts "=========================================================="
puts "VIVADO IMPLEMENTATION COMPLETE. REPORTS IN: $report_dir"
puts "=========================================================="