# WireCut timing constraints (ihp-sg13cmos5l, 60 MHz locked)
# Matches LibreLane base.sdc with split setup/hold clock uncertainty
# (period jitter cancels on same-edge hold checks; +/-5% OCV derate remains active)

create_clock -name clk -period 16.6600 [get_ports {clk}]

if { [info exists ::env(OPENLANE_SDC_IDEAL_CLOCKS)] && $::env(OPENLANE_SDC_IDEAL_CLOCKS) } {
    unset_propagated_clock [all_clocks]
} else {
    set_propagated_clock [all_clocks]
}

set_clock_transition 0.1500 [get_clocks {clk}]
set_clock_uncertainty -setup 0.2500 [get_clocks {clk}]
set_clock_uncertainty -hold 0.1000 [get_clocks {clk}]

set non_clk_inputs [remove_from_collection [all_inputs] [get_ports {clk}]]
set_input_delay 3.3320 -clock [get_clocks {clk}] -add_delay $non_clk_inputs
set_output_delay 3.3320 -clock [get_clocks {clk}] -add_delay [all_outputs]

set_load -pin_load 0.0060 [all_outputs]
set_driving_cell -lib_cell sg13cmos5l_buf_4 -pin {X} -input_transition_rise 0.0000 -input_transition_fall 0.0000 [all_inputs]

set_timing_derate -early 0.9500
set_timing_derate -late 1.0500

set_max_fanout 20.0000 [current_design]
