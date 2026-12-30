add_executable(simple_ng simple_ng.c)
target_link_libraries(simple_ng soem)
install(TARGETS simple_ng DESTINATION bin)

add_executable(simple_ng_mod simple_ng_mod.c)
target_link_libraries(simple_ng_mod soem)

add_executable(simple_ng_vel simple_ng_vel.c)
target_link_libraries(simple_ng_vel soem)

add_executable(simple_ng_vel_real simple_ng_vel_real.c)
target_link_libraries(simple_ng_vel_real soem)

add_executable(simple_ng_vel_control simple_ng_vel_control.c)
target_link_libraries(simple_ng_vel_control soem)

add_executable(simple_ng_torque simple_ng_torque.c)
target_link_libraries(simple_ng_torque soem)

add_executable(simple_ng_tor1 simple_ng_tor1.c)
target_link_libraries(simple_ng_tor1 soem)

add_executable(simple_cyc_torque simple_cyc_torque.c)
target_link_libraries(simple_cyc_torque soem)

add_executable(simple_1 simple_1.c)
target_link_libraries(simple_1 soem)

add_executable(simple_2 simple_2.c)
target_link_libraries(simple_2 soem)

add_executable(simple_3 simple_3.c)
target_link_libraries(simple_3 soem)

add_executable(simple_4 simple_4.c)
target_link_libraries(simple_4 soem)

add_executable(simple_5 simple_5.c)
target_link_libraries(simple_5 soem)

add_executable(simple_5_fixed simple_5_fixed.c)
target_link_libraries(simple_5_fixed soem)

add_executable(simple_5_working simple_5_working.c)
target_link_libraries(simple_5_working soem)

add_executable(simple_6 simple_6.c)
target_link_libraries(simple_6 soem)

add_executable(simple_7 simple_7.c)
target_link_libraries(simple_7 soem)

add_executable(simple_8 simple_8.c)
target_link_libraries(simple_8 soem)

add_executable(simple_10 simple_10.c)
target_link_libraries(simple_10 soem)

add_executable(simple_9 simple_9.c)
target_link_libraries(simple_9 soem)

add_executable(simple_11 simple_11.c)
target_link_libraries(simple_11 soem)

add_executable(simple_20 simple_20.c)
target_link_libraries(simple_20 soem)

add_executable(simple_21 simple_21.c)
target_link_libraries(simple_21 soem)

add_executable(simple_22 simple_22.c)
target_link_libraries(simple_22 soem)
