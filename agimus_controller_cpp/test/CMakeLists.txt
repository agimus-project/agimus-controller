# The test dependencies are found in the top-level CMakeLists.txt.
include(${doctest_DIR}/doctest.cmake) # doctest_discover_tests

# Allocation hook, RT guard and the single doctest main. An OBJECT library, so
# that the replaced malloc/new are always linked into every test executable.
if(AGIMUS_CONTROLLER_RTSAN)
    set(AGIMUS_RT_COUNTING rt/rtsan_counting.cpp)
else()
    set(AGIMUS_RT_COUNTING rt/allocation_hook.cpp)
endif()
add_library(
    agimus_rt_test_support
    OBJECT
    ${AGIMUS_RT_COUNTING}
    rt/doctest_main.cpp
    rt/rt_guard.cpp
)
target_include_directories(agimus_rt_test_support PUBLIC rt)
if(AGIMUS_CONTROLLER_RTSAN)
    # PUBLIC: every test executable gets the runtime and the macro.
    target_compile_definitions(agimus_rt_test_support PUBLIC AGIMUS_RTSAN)
    target_compile_options(
        agimus_rt_test_support
        PUBLIC -fsanitize=realtime -Wno-function-effects
    )
    target_link_options(agimus_rt_test_support PUBLIC -fsanitize=realtime)
    set(AGIMUS_TEST_PROPERTIES
        PROPERTIES
        ENVIRONMENT
        "RTSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/rt/rtsan_suppressions.txt"
    )
endif()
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
if(AGIMUS_CONTROLLER_WITH_COLMPC)
    list(
        APPEND AGIMUS_TESTS
        test_colmpc_activations
        test_colmpc_collision2
        test_colmpc_residuals
        test_ocp_collision_avoidance
        test_ocp_colmpc
    )
endif()
if(AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK)
    list(APPEND AGIMUS_TESTS test_force_feedback_parity test_soft_contact)
endif()
foreach(test_name ${AGIMUS_TESTS})
    add_executable(${test_name} ${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE agimus_rt_test_support)
    jrl_target_set_default_compile_options(${test_name} PRIVATE)
    doctest_discover_tests(${test_name} ${AGIMUS_TEST_PROPERTIES})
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
target_compile_definitions(
    agimus_panda_ocp_fixtures
    PRIVATE AGIMUS_TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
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

# The colmpc tests build colmpc models by hand (colmpc is a private
# dependency of the library). Fixtures of the type tests: their own
# translation unit (compile RAM). colmpc's StateMultibody and free forward
# dynamics are instantiated in the library (src/toml_types/colmpc_state.cpp,
# colmpc_dynamics.cpp).
if(AGIMUS_CONTROLLER_WITH_COLMPC)
    add_library(agimus_colmpc_fixtures STATIC colmpc_fixtures.cpp)
    target_link_libraries(
        agimus_colmpc_fixtures
        PUBLIC agimus_panda_ocp_fixtures doctest::doctest colmpc::colmpc
    )
    jrl_target_set_default_compile_options(agimus_colmpc_fixtures PRIVATE)
    foreach(
        test_name
        test_colmpc_activations
        test_colmpc_collision2
        test_colmpc_residuals
    )
        target_link_libraries(
            ${test_name}
            PRIVATE agimus_colmpc_fixtures colmpc::colmpc
        )
    endforeach()
    target_link_libraries(
        test_ocp_colmpc
        PRIVATE agimus_panda_ocp_fixtures colmpc::colmpc
    )
    target_link_libraries(
        test_ocp_collision_avoidance
        PRIVATE agimus_mpc_fixtures colmpc::colmpc
    )
    # Temporary (colmpc#209): the colmpc headers that colmpc 0.4.0 does not
    # install (top-level CMakeLists.txt).
    foreach(
        target
        agimus_colmpc_fixtures
        test_colmpc_activations
        test_colmpc_collision2
        test_colmpc_residuals
        test_ocp_collision_avoidance
        test_ocp_colmpc
    )
        target_include_directories(
            ${target}
            SYSTEM
            PRIVATE ${AGIMUS_COLMPC_EXTRA_INCLUDE_DIR}
        )
    endforeach()
endif()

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

set(AGIMUS_OCP_FILE_TESTS
    test_ocp_definition
    test_ocp_from_toml
    test_toml_parity
)
if(AGIMUS_CONTROLLER_WITH_COLMPC)
    # The collision_avoidance.toml case needs the colmpc types.
    target_compile_definitions(
        test_ocp_definition
        PRIVATE AGIMUS_CONTROLLER_WITH_COLMPC
    )
    list(APPEND AGIMUS_OCP_FILE_TESTS test_ocp_collision_avoidance)
endif()
foreach(test_name ${AGIMUS_OCP_FILE_TESTS})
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

if(AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK)
    target_link_libraries(
        test_soft_contact
        PRIVATE agimus_panda_ocp_fixtures force_feedback_mpc::force_feedback_mpc
    )
    target_link_libraries(
        test_force_feedback_parity
        PRIVATE agimus_mpc_fixtures
    )
    target_compile_definitions(
        test_force_feedback_parity
        PRIVATE
            AGIMUS_OCP_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources/ocp"
    )
endif()
