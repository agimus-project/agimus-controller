# The test dependencies are found in the top-level CMakeLists.txt.
include(${doctest_DIR}/doctest.cmake) # doctest_discover_tests

# Allocation hook, RT guard and the single doctest main. An OBJECT library, so
# that the replaced malloc/new are always linked into every test executable.
add_library(
    agimus_rt_test_support
    OBJECT
    rt/allocation_hook.cpp
    rt/doctest_main.cpp
    rt/rt_guard.cpp
)
target_include_directories(agimus_rt_test_support PUBLIC rt)
target_link_libraries(
    agimus_rt_test_support
    PUBLIC agimus_controller_cpp doctest::doctest
)

set(AGIMUS_TESTS
    test_cost_updater
    test_fixed_capacity
    test_mpc
    test_mpc_data
    test_ocp
    test_ocp_builders
    test_ocp_definition
    test_ocp_from_toml
    test_ocp_params
    test_robot_models
    test_robot_models_more
    test_rt_harness
    test_toml_parity
    test_trajectory_buffer
    test_trajectory_point
    test_warm_start
)
foreach(test_name ${AGIMUS_TESTS})
    add_executable(${test_name} ${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE agimus_rt_test_support)
    jrl_target_set_default_compile_options(${test_name} PRIVATE)
    doctest_discover_tests(${test_name})
endforeach()

# Fixtures of test_robot_models(_more): their own translation unit, to keep
# each test file under the compile-RAM limit.
add_library(agimus_robot_models_fixtures STATIC robot_models_fixtures.cpp)
target_link_libraries(
    agimus_robot_models_fixtures
    PUBLIC agimus_controller_cpp doctest::doctest
    # Defines EXAMPLE_ROBOT_DATA_MODEL_DIR.
    PRIVATE example-robot-data::example-robot-data
)
jrl_target_set_default_compile_options(agimus_robot_models_fixtures PRIVATE)
foreach(
    test_name
    test_robot_models
    test_robot_models_more
    test_ocp_builders
    test_warm_start
)
    target_link_libraries(${test_name} PRIVATE agimus_robot_models_fixtures)
endforeach()

# Panda fixtures of test_ocp and test_cost_updater: their own translation
# unit, to keep each test file under the compile-RAM limit.
add_library(agimus_panda_ocp_fixtures STATIC panda_ocp.cpp)
# Creates crocoddyl::ActivationModelWeightedQuad: built with NDEBUG, as
# examples/goal_reaching_ocp.cpp (see examples/CMakeLists.txt).
set_source_files_properties(panda_ocp.cpp PROPERTIES COMPILE_OPTIONS -DNDEBUG)
target_link_libraries(
    agimus_panda_ocp_fixtures
    PUBLIC agimus_controller_cpp
    # Defines EXAMPLE_ROBOT_DATA_MODEL_DIR.
    PRIVATE example-robot-data::example-robot-data
)
jrl_target_set_default_compile_options(agimus_panda_ocp_fixtures PRIVATE)
foreach(
    test_name
    test_cost_updater
    test_mpc
    test_ocp
    test_ocp_builders
    test_ocp_from_toml
    test_toml_parity
    test_warm_start
)
    target_link_libraries(${test_name} PRIVATE agimus_panda_ocp_fixtures)
endforeach()

target_link_libraries(test_ocp_builders PRIVATE agimus_controller_examples)

# Fixtures of test_mpc (mpc_goal_reaching.toml, goal-reaching MPC, unicycle) and
# the ocp_goal_reaching.toml inputs of test_ocp_from_toml and the
# ocp_goal_reaching_generic.toml, ocp_visual_servoing.toml and
# mpc_goal_reaching_generic.toml data of test_toml_parity: their own translation
# unit, so that only it parses the Python data (compile RAM).
add_library(agimus_mpc_fixtures STATIC mpc_fixtures.cpp)
target_link_libraries(
    agimus_mpc_fixtures
    PUBLIC agimus_panda_ocp_fixtures agimus_controller_examples
    PRIVATE tomlplusplus::tomlplusplus
)
target_compile_definitions(
    agimus_mpc_fixtures
    PRIVATE AGIMUS_PYTHON_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/python_data"
)
jrl_target_set_default_compile_options(agimus_mpc_fixtures PRIVATE)
target_link_libraries(test_mpc PRIVATE agimus_mpc_fixtures)
target_link_libraries(test_ocp_from_toml PRIVATE agimus_mpc_fixtures)
target_link_libraries(test_toml_parity PRIVATE agimus_mpc_fixtures)
# test_mpc calls omp_get_thread_limit() itself: link OpenMP explicitly (it
# only comes through crocoddyl's link interface in some builds).
target_link_libraries(test_mpc PRIVATE OpenMP::OpenMP_CXX)

# Python data written by test/python_data/generate.py.
foreach(test_name test_ocp test_ocp_builders test_ocp_params test_warm_start)
    target_link_libraries(${test_name} PRIVATE tomlplusplus::tomlplusplus)
    target_compile_definitions(
        ${test_name}
        PRIVATE AGIMUS_PYTHON_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/python_data"
    )
endforeach()

foreach(test_name test_ocp_definition test_ocp_from_toml test_toml_parity)
    target_compile_definitions(
        ${test_name}
        PRIVATE
            AGIMUS_OCP_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources/ocp"
    )
endforeach()

add_test(
    NAME check_rt_coverage
    COMMAND
        Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/check_rt_coverage.py
        --include ${PROJECT_SOURCE_DIR}/include --tests
        ${CMAKE_CURRENT_SOURCE_DIR}
)
