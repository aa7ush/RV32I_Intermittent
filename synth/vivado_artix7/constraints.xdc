# Primary 50 MHz System Clock (20.0 ns period)
create_clock -period 20.000 -name sys_clk [get_ports clk]

# False path on asynchronous manufacturing cold reset
set_false_path -from [get_ports cold_rst]