add_executable(vbi_bag
    src/main.cpp
    src/bag_record.cpp
    src/bag_ops.cpp
    src/bag_export.cpp
)
set_target_properties(vbi_bag PROPERTIES OUTPUT_NAME vbi-bag)
vbi_project_options(vbi_bag)

target_link_libraries(vbi_bag PRIVATE
    vbi::mcap
    vbi::meta
    vbi::cdr
    nlohmann_json::nlohmann_json
    Threads::Threads
)

install(TARGETS vbi_bag
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
)
