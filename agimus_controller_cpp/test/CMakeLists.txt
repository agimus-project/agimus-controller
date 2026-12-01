find_package(doctest REQUIRED)
include(${doctest_DIR}/doctest.cmake) # doctest_discover_tests
find_package(example-robot-data REQUIRED)
find_package(tomlplusplus REQUIRED) # Golden files (test/golden); tests only.
find_package(Python3 REQUIRED COMPONENTS Interpreter)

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
    target_compile_options(${test_name} PRIVATE -Wall -Wextra)
    doctest_discover_tests(${test_name} ${AGIMUS_TEST_PROPERTIES})
endforeach()

# example-robot-data's config only provides its include directory: the models
# are in <prefix>/share/example-robot-data.
get_filename_component(
    AGIMUS_EXAMPLE_ROBOT_DATA_DIR
    "${example-robot-data_INCLUDE_DIRS}/../share/example-robot-data"
    ABSOLUTE
)
# Fixtures of test_robot_models(_more): their own translation unit, to keep
# each test file under the compile-RAM limit.
add_library(agimus_robot_models_fixtures STATIC robot_models_fixtures.cpp)
target_link_libraries(
    agimus_robot_models_fixtures
    PUBLIC agimus_controller_cpp doctest::doctest
)
target_compile_definitions(
    agimus_robot_models_fixtures
    PRIVATE AGIMUS_EXAMPLE_ROBOT_DATA_DIR="${AGIMUS_EXAMPLE_ROBOT_DATA_DIR}"
)
target_compile_options(agimus_robot_models_fixtures PRIVATE -Wall -Wextra)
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
# src/ocp_builders.cpp (see the top-level CMakeLists.txt).
set_source_files_properties(panda_ocp.cpp PROPERTIES COMPILE_OPTIONS -DNDEBUG)
target_link_libraries(agimus_panda_ocp_fixtures PUBLIC agimus_controller_cpp)
target_compile_definitions(
    agimus_panda_ocp_fixtures
    PRIVATE
        AGIMUS_EXAMPLE_ROBOT_DATA_DIR="${AGIMUS_EXAMPLE_ROBOT_DATA_DIR}"
        AGIMUS_TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
)
target_compile_options(agimus_panda_ocp_fixtures PRIVATE -Wall -Wextra)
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
    target_compile_options(agimus_colmpc_fixtures PRIVATE -Wall -Wextra)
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

# Fixtures of test_mpc (golden set G10a, goal-reaching MPC, unicycle) and the
# G5 inputs of test_ocp_from_toml and golden sets G6, G8, G10b of
# test_toml_parity: their own translation unit, so that only it parses golden
# TOML (compile RAM).
add_library(agimus_mpc_fixtures STATIC mpc_fixtures.cpp)
target_link_libraries(
    agimus_mpc_fixtures
    PUBLIC agimus_panda_ocp_fixtures
    PRIVATE tomlplusplus::tomlplusplus
)
target_compile_definitions(
    agimus_mpc_fixtures
    PRIVATE AGIMUS_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/golden"
)
target_compile_options(agimus_mpc_fixtures PRIVATE -Wall -Wextra)
target_link_libraries(test_mpc PRIVATE agimus_mpc_fixtures)
target_link_libraries(test_ocp_from_toml PRIVATE agimus_mpc_fixtures)
target_link_libraries(test_toml_parity PRIVATE agimus_mpc_fixtures)
# test_mpc calls omp_get_thread_limit() itself: link OpenMP explicitly (it
# only comes through crocoddyl's link interface in some builds).
target_link_libraries(test_mpc PRIVATE OpenMP::OpenMP_CXX)

# Golden files written by test/golden/generate_golden.py.
foreach(test_name test_ocp test_ocp_builders test_ocp_params test_warm_start)
    target_link_libraries(${test_name} PRIVATE tomlplusplus::tomlplusplus)
    target_compile_definitions(
        ${test_name}
        PRIVATE AGIMUS_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/golden"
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
