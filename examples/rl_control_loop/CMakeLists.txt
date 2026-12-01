add_executable(vbi_rl_sim_plant sim_plant.cpp)
target_link_libraries(vbi_rl_sim_plant PRIVATE vbi::control)
vbi_project_options(vbi_rl_sim_plant)

add_executable(vbi_rl_controller policy_controller.cpp)
target_link_libraries(vbi_rl_controller PRIVATE vbi::control)
vbi_project_options(vbi_rl_controller)
