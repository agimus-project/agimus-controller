# Examples: code that shows how to use the library, not part of its API (not
# installed). The official way to build an OCP is an OCP file (crocoddyl-toml).
# crocoddyl's ActivationModelWeightedQuad has a member only without NDEBUG
# (Arr_, crocoddyl/core/activations/weighted-quadratic.hpp), and crocoddyl and
# crocoddyl-toml are release builds. A translation unit that creates one
# without NDEBUG emits a make_shared control block that destroys Arr_; the
# process then uses that copy for crocoddyl-toml's objects too, which have no
# Arr_ (heap corruption). Create them as the libraries see them. An option,
# not a definition, so that it comes after the RT checks' -UNDEBUG.
set_source_files_properties(
    goal_reaching_ocp.cpp
    PROPERTIES COMPILE_OPTIONS -DNDEBUG
)

add_library(agimus_controller_examples STATIC goal_reaching_ocp.cpp)
target_include_directories(
    agimus_controller_examples
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(agimus_controller_examples PUBLIC agimus_controller_cpp)
jrl_target_set_default_compile_options(agimus_controller_examples PRIVATE)
