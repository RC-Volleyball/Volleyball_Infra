add_executable(vbi_stereo_pub publisher.cpp)
target_link_libraries(vbi_stereo_pub PRIVATE vbi::meta)
vbi_project_options(vbi_stereo_pub)

add_executable(vbi_stereo_sub subscriber.cpp)
target_link_libraries(vbi_stereo_sub PRIVATE vbi::meta)
vbi_project_options(vbi_stereo_sub)
