add_executable(vbi_sys src/vbi_sys.cpp)
set_target_properties(vbi_sys PROPERTIES OUTPUT_NAME vbi-sys)
target_link_libraries(vbi_sys PRIVATE
    vbi::control
    nlohmann_json::nlohmann_json)
vbi_project_options(vbi_sys)

add_executable(vbi_diag
    src/vbi_diag.cpp
    src/shm_inspect.cpp)
set_target_properties(vbi_diag PROPERTIES OUTPUT_NAME vbi-diag)
target_link_libraries(vbi_diag PRIVATE
    vbi::control
    nlohmann_json::nlohmann_json)
vbi_project_options(vbi_diag)

install(TARGETS vbi_sys vbi_diag
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
