onerror {quit -code 1 -force}
onbreak {quit -code 1 -force}
if {![file exists work]} {vlib work}
vmap work work
vcom -2008 rtl/vertex_types.vhd
vcom -2008 rtl/vertex_screen.vhd
vcom -2008 tb/tb_vertex_screen.vhd
vsim -voptargs=+acc work.tb_vertex_screen
set BreakOnAssertion 2
add wave sim:/tb_vertex_screen/clk sim:/tb_vertex_screen/start
add wave sim:/tb_vertex_screen/busy sim:/tb_vertex_screen/bias_ready
add wave sim:/tb_vertex_screen/term_ready sim:/tb_vertex_screen/out_valid
add wave -radix hexadecimal sim:/tb_vertex_screen/keep_raw sim:/tb_vertex_screen/keep_guarded
run -all
if {[examine -radix binary sim:/tb_vertex_screen/done] ne "1"} {error "No completed test"}
puts "Vertex RTL tests completed. Hardware timing, host transfer and safety equivalence remain unvalidated."
