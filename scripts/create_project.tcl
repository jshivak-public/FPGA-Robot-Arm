# AI-assisted project setup. Run from the Vivado Tcl console:
# source C:/path/to/RobotArm_Vivado/scripts/create_project.tcl
set root [file normalize [file join [file dirname [info script]] ..]]
set build [file join $root vivado_project]
set part xc7s50csga324-1
# Change the part here, if necessary, before creating the project.
# Reuse an existing project rather than overwriting it.
if {[file exists [file join $build RobotArm.xpr]]} {
    puts "Project already exists. Open [file join $build RobotArm.xpr] or delete the generated vivado_project folder to regenerate."
    return
}
create_project RobotArm $build -part $part
set_property target_language Verilog [current_project]
add_files -norecurse [glob -directory [file join $root rtl] *.sv]
add_files -fileset sim_1 -norecurse [glob -directory [file join $root sim] *.sv]
set_property top robot_arm_top [get_filesets sources_1]
set_property top tb_robot_arm_top [get_filesets sim_1]
set_property target_simulator XSim [current_project]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1
puts "Created simulation-first RobotArm.xpr. No XDC or bitstream is included."
puts "Select Run Simulation > Run Behavioral Simulation, then run all."
