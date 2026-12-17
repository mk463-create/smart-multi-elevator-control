# Run in the xsim Tcl console after launching the simulation with tb_demo as top:
#   source <path>/demo_waves.tcl
# Then type  run all  at each pause.  If a radix is rejected, right-click the signal -> Radix.

set top /tb_demo
proc grp {name sigs} {
    global top
    set g [add_wave_group $name]
    foreach {sig radix} $sigs {
        catch { add_wave -into $g -radix $radix $top/$sig }
    }
}

catch { add_wave -radix ascii $top/phase_txt }
grp {Car0} {c0_floor unsigned c0_dir_txt ascii c0_door_txt ascii c0_moving bin c0_pending hex}
grp {Car1} {c1_floor unsigned c1_dir_txt ascii c1_door_txt ascii c1_moving bin c1_pending hex}
grp {Bus}  {awvalid bin awaddr hex wdata hex arvalid bin araddr hex rdata hex}
catch { wave_zoom_full }
puts "waves added: phase label + Car0 + Car1 + AXI bus"
