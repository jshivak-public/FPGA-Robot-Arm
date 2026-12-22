# Source in Vivado's Tcl console AFTER opening generated RobotArm.xpr.
# Inspect each XSIM transcript: every bench prints PASS only at its final check.
foreach tb {tb_ik tb_motion tb_servo_bus tb_robot_arm_top tb_integration tb_host_uart} {
    catch {close_sim}
    set_property top $tb [get_filesets sim_1]
    update_compile_order -fileset sim_1
    puts "=== RUNNING $tb ==="
    launch_simulation -simset sim_1 -mode behavioral
    run all
    close_sim
}
set_property top tb_robot_arm_top [get_filesets sim_1]
puts "Review console for PASS messages and absence of fatal/error assertions."
