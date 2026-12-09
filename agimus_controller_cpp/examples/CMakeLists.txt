# Examples: code that shows how to use the library, not part of its API (not
# installed). The official way to build an OCP is an OCP file (crocoddyl-toml).
add_library(agimus_controller_examples STATIC goal_reaching_ocp.cpp)
target_include_directories(
    agimus_controller_examples
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(agimus_controller_examples PUBLIC agimus_controller_cpp)
jrl_target_set_default_compile_options(agimus_controller_examples PRIVATE)
