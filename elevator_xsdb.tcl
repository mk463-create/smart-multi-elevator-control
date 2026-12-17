# Helper commands for driving the elevator over JTAG from XSDB/XSCT (no Jupyter).
# Usage inside xsdb:   source elevator_xsdb.tcl
# EDIT BASE below to the address shown in Vivado's Address Editor for elevator_top.

set BASE 0x40000000
set CTRL 0          ;# shadow of the CTRL level bits (CTRL is write-only in the map)

# ---- low level -----------------------------------------------------------
proc rd {off} {
    global BASE
    set a [format 0x%X [expr {$BASE + $off}]]
    set v [mrd -force -value $a]
    if {[string is wideinteger -strict $v]} { return [expr {$v}] }
    return [expr "0x$v"]
}
proc wr {off val} {
    global BASE
    mwr -force [format 0x%X [expr {$BASE + $off}]] $val
}

# ---- checks ----------------------------------------------------------------
proc selftest {} {
    set v [rd 0x38]
    if {$v == 0xE1E70001} { puts "OK: VERSION = 0xE1E70001, registers reachable" } \
    else { puts [format "NOT OK: VERSION read 0x%08X (expected 0xE1E70001). Check BASE address / bitstream / rd proc." $v] }
}

# ---- calls -----------------------------------------------------------------
# hall <floor> <up|down>
proc hall {floor dir} {
    set d [expr {$dir eq "up" ? 8 : 0}]
    wr 0x00 [expr {(1<<8) | $d | $floor}]
}
# incar <car 0|1> <floor>
proc incar {car floor} {
    wr 0x00 [expr {(1<<8) | (1<<4) | ($car<<5) | $floor}]
}

# ---- control bits (levels) -------------------------------------------------
proc ctrl_bit {bit on} {
    global CTRL
    if {$on} { set CTRL [expr {$CTRL | (1<<$bit)}] } else { set CTRL [expr {$CTRL & ~(1<<$bit)}] }
    wr 0x04 $CTRL
}
proc emergency {car on} { ctrl_bit $car $on }
proc overload  {car on} { ctrl_bit [expr {2+$car}] $on }
proc fire      {on}     { ctrl_bit 4 $on }
proc dooropen  {car on} { ctrl_bit [expr {5+$car}] $on }
proc auto      {on}     { ctrl_bit 7 $on }
# self-clearing strobes: 8 soft reset, 9 stats clear, 10 events clear
proc strobe {bit} { global CTRL; wr 0x04 [expr {$CTRL | (1<<$bit)}]; wr 0x04 $CTRL }
proc softreset {}  { strobe 8 }
proc statsclear {} { strobe 9 }
proc eventsclear {} { strobe 10 }

# ---- timing (seconds, assumes the 100 MHz PL clock) ------------------------
proc timing {travel_s hold_s} {
    wr 0x18 [expr {int($travel_s*100000000)}]
    wr 0x1C [expr {int($hold_s*100000000)}]
}
proc rate {s} { wr 0x20 [expr {int($s*100000000)}] }

# ---- text dashboard --------------------------------------------------------
proc car_line {name v pend} {
    set dirs  {IDLE UP DOWN ??}
    set doors {CLOSED OPENING OPEN CLOSING}
    return [format "%s floor %d  %-4s door %-7s moving %d  oos %d  stops %2d  pending %06X" \
        $name [expr {$v & 7}] [lindex $dirs [expr {($v>>3)&3}]] [lindex $doors [expr {($v>>5)&3}]] \
        [expr {($v>>7)&1}] [expr {($v>>8)&1}] [expr {($v>>9)&31}] $pend]
}
proc show {} {
    puts [car_line "CAR0" [rd 0x08] [rd 0x10]]
    puts [car_line "CAR1" [rd 0x0C] [rd 0x14]]
    set s [rd 0x2C]; set t [rd 0x30]; set m [rd 0x34]; set e [rd 0x3C]
    puts [format "served %d  total_wait %d ms  max_wait %d ms  avg %d ms  dropped_event %d" \
        $s $t $m [expr {$s ? $t/$s : 0}] [expr {$e & 1}]]
}
# watch <seconds>   refresh every 0.5 s
proc watch {secs} {
    for {set i 0} {$i < $secs*2} {incr i} { puts "--"; show; after 500 }
}
puts "loaded. Try: selftest, timing 1 3, hall 3 up, show, watch 10, fire 1, fire 0, auto 1"
