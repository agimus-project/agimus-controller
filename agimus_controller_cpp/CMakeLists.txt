cmake_minimum_required(VERSION 3.22)
project(agimus_controller_cpp VERSION 0.0.0 LANGUAGES CXX)

# pinocchio and coal look Boost up through its own CMake config. A default,
# not cmake_policy(): jrl_find_package runs under the policies of jrl.cmake.
set(CMAKE_POLICY_DEFAULT_CMP0167 NEW)
find_package(jrl-cmakemodules REQUIRED CONFIG)
jrl_configure_defaults()

jrl_option(BUILD_SHARED_LIBS "Build shared libraries" ON)
jrl_option(BUILD_TESTING "Build unit tests" ON)
jrl_option(
    AGIMUS_CONTROLLER_BUILD_BENCHMARKS
    "Build benchmark/bench_mpc (needs BUILD_TESTING for the fixtures). Use Release with AGIMUS_CONTROLLER_RT_CHECKS=OFF."
    OFF
)
jrl_option(
    AGIMUS_CONTROLLER_RT_CHECKS
    "Real-time checks: EIGEN_RUNTIME_NO_MALLOC, NaN-initialized Eigen objects and assertions on. Not for production or benchmarks."
    ${BUILD_TESTING}
)
jrl_option(
    AGIMUS_CONTROLLER_RTSAN
    "Build the tests with clang's RealtimeSanitizer (clang 20 or newer); run only the Rt* tests but RtHarness*. doc/rt_safety.md."
    OFF
)
jrl_option(
    AGIMUS_CONTROLLER_WITH_COLMPC
    "The colmpc types of OCP files (doc/ocp_files.md): collision residuals and exp activations."
    ON
)
jrl_option(
    AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK
    "The soft-contact types of OCP files (doc/ocp_files.md), from force_feedback_mpc."
    ON
)

# No versions here (review of #360): the oldest supported versions are in
# doc/environment.md (platform matrix).
# Each package before those whose configuration imports its targets, so that
# the generated configuration finds a target through its own package.
jrl_find_package(Eigen3 CONFIG REQUIRED EXPECTED_TARGETS Eigen3::Eigen)
jrl_find_package(coal CONFIG REQUIRED EXPECTED_TARGETS coal::coal)
jrl_find_package(
    pinocchio
    CONFIG
    REQUIRED
    EXPECTED_TARGETS pinocchio::pinocchio
)
# crocoddyl's config links OpenMP::OpenMP_CXX without looking it up.
jrl_find_package(OpenMP REQUIRED COMPONENTS CXX)
jrl_find_package(
    crocoddyl
    CONFIG
    REQUIRED
    EXPECTED_TARGETS crocoddyl::crocoddyl
)
# Exported by jrl-cmakemodules as crocoddyl-toml::crocoddyl-toml.
jrl_find_package(
    crocoddyl-toml
    CONFIG
    REQUIRED
    EXPECTED_TARGETS crocoddyl-toml::crocoddyl-toml
)
jrl_find_package(
    mim_solvers
    CONFIG
    REQUIRED
    EXPECTED_TARGETS mim_solvers::mim_solvers
)
if(AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK)
    jrl_find_package(
        force_feedback_mpc
        CONFIG
        REQUIRED
        EXPECTED_TARGETS force_feedback_mpc::force_feedback_mpc
    )
endif()
if(AGIMUS_CONTROLLER_WITH_COLMPC)
    jrl_find_package(colmpc CONFIG REQUIRED EXPECTED_TARGETS colmpc::colmpc)
    # Temporary: remove when colmpc#209 is released. colmpc 0.4.0 does not
    # install the headers of its StateMultibody, its free forward dynamics and
    # ResidualDistanceCollision2. nix provides them from colmpc's sources
    # (nix/colmpc-extra-headers.nix).
    # TODO(ROS CI): the ROS colmpc package lacks them too; industrial_ci fails
    # here until colmpc#209 is released.
    find_path(
        AGIMUS_COLMPC_EXTRA_INCLUDE_DIR
        colmpc/residual-distance-collision-2.hxx
        HINTS ${colmpc_INCLUDE_DIRS}
    )
    if(NOT AGIMUS_COLMPC_EXTRA_INCLUDE_DIR)
        message(
            FATAL_ERROR
            "colmpc/residual-distance-collision-2.hxx not found: colmpc 0.4.0 "
            "does not install it (colmpc#209). Install colmpc's headers from "
            "a version with colmpc#209, or set AGIMUS_COLMPC_EXTRA_INCLUDE_DIR, "
            "or turn AGIMUS_CONTROLLER_WITH_COLMPC off."
        )
    endif()
endif()
if(BUILD_TESTING)
    jrl_find_package(
        doctest
        CONFIG
        REQUIRED
        EXPECTED_TARGETS doctest::doctest
    )
    jrl_find_package(
        example-robot-data
        CONFIG
        REQUIRED
        EXPECTED_TARGETS example-robot-data::example-robot-data
    )
    # Python data (test/python_data); tests only.
    jrl_find_package(
        tomlplusplus
        CONFIG
        REQUIRED
        EXPECTED_TARGETS tomlplusplus::tomlplusplus
    )
    jrl_find_package(Python3 REQUIRED COMPONENTS Interpreter)
endif()

add_library(
    agimus_controller_cpp
    src/cost_updater.cpp
    src/mpc.cpp
    src/mpc_data.cpp
    src/ocp.cpp
    src/ocp_builders.cpp
    src/ocp_definition.cpp
    src/ocp_params.cpp
    src/robot_models.cpp
    src/rt_residual_state.cpp
    src/status.cpp
    src/trajectory_buffer.cpp
    src/trajectory_point.cpp
    src/value_function_cost.cpp
    src/warm_start.cpp
)
add_library(
    agimus_controller_cpp::agimus_controller_cpp
    ALIAS agimus_controller_cpp
)
target_include_directories(
    agimus_controller_cpp
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(
    agimus_controller_cpp
    PUBLIC
        Eigen3::Eigen
        coal::coal
        crocoddyl::crocoddyl
        crocoddyl-toml::crocoddyl-toml
        mim_solvers::mim_solvers
        pinocchio::pinocchio
)
jrl_target_set_default_compile_options(agimus_controller_cpp PRIVATE)
jrl_target_headers(
    agimus_controller_cpp
    PUBLIC
    HEADERS
        include/agimus_controller/cost_updater.hpp
        include/agimus_controller/fixed_capacity.hpp
        include/agimus_controller/mpc.hpp
        include/agimus_controller/mpc_data.hpp
        include/agimus_controller/ocp.hpp
        include/agimus_controller/ocp_builders.hpp
        include/agimus_controller/ocp_definition.hpp
        include/agimus_controller/ocp_params.hpp
        include/agimus_controller/robot_models.hpp
        include/agimus_controller/rt_residual_state.hpp
        include/agimus_controller/status.hpp
        include/agimus_controller/trajectory_buffer.hpp
        include/agimus_controller/trajectory_point.hpp
        include/agimus_controller/value_function_cost.hpp
        include/agimus_controller/warm_start.hpp
    BASE_DIRS include
)

# Types of OCP files registered by agimus_controller_cpp (doc/ocp_files.md):
# a schema file each, parsed and registered by code that crocoddyl-toml
# generates in namespace agimus_controller_cpp, and a build function each.
if(AGIMUS_CONTROLLER_WITH_COLMPC)
    crocoddyl_toml_add_types(
        agimus_controller_cpp
        FAMILY activation
        SCHEMAS
            schemas/toml/activation/colmpc_exp.schema.json
            schemas/toml/activation/colmpc_quad_exp.schema.json
    )
    crocoddyl_toml_add_types(
        agimus_controller_cpp
        FAMILY residual
        SCHEMAS
            schemas/toml/residual/colmpc_distance_collision.schema.json
            schemas/toml/residual/colmpc_distance_collision2.schema.json
    )
    crocoddyl_toml_add_types(
        agimus_controller_cpp
        FAMILY dynamics
        SCHEMAS schemas/toml/dynamics/colmpc_free_fwd.schema.json
    )
    target_sources(
        agimus_controller_cpp
        PRIVATE
            src/toml_types/colmpc_activations.cpp
            src/toml_types/colmpc_dynamics.cpp
            src/toml_types/colmpc_residuals.cpp
            src/toml_types/colmpc_state.cpp
    )
    # An instantiation of colmpc's StateMultibody, nothing else: its debug
    # information alone takes the translation unit over 2 GB of compile RAM
    # (R6) at -O3 -g; -g1 keeps the line tables.
    set_source_files_properties(
        src/toml_types/colmpc_state.cpp
        PROPERTIES COMPILE_OPTIONS -g1
    )
    # colmpc is header-only (its library is empty) and no public header of
    # ours includes it: private, but the installed config still finds it, for
    # static builds.
    target_link_libraries(agimus_controller_cpp PRIVATE colmpc::colmpc)
    target_include_directories(
        agimus_controller_cpp
        SYSTEM
        PRIVATE ${AGIMUS_COLMPC_EXTRA_INCLUDE_DIR}
    )
    # ocp_definition.cpp calls the generated registration function.
    target_compile_definitions(
        agimus_controller_cpp
        PRIVATE AGIMUS_CONTROLLER_WITH_COLMPC
    )
endif()
if(AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK)
    crocoddyl_toml_add_types(
        agimus_controller_cpp
        FAMILY dynamics
        SCHEMAS
            schemas/toml/dynamics/soft_contact_1d.schema.json
            schemas/toml/dynamics/soft_contact_3d.schema.json
    )
    crocoddyl_toml_add_types(
        agimus_controller_cpp
        FAMILY integrator
        SCHEMAS schemas/toml/integrator/soft_contact_euler.schema.json
    )
    target_sources(
        agimus_controller_cpp
        PRIVATE
            src/soft_contact_updater.cpp
            src/toml_types/soft_contact.cpp
            src/warm_start_force_feedback.cpp
    )
    target_link_libraries(
        agimus_controller_cpp
        PRIVATE force_feedback_mpc::force_feedback_mpc
    )
    # ocp_definition.cpp calls the generated registration function.
    target_compile_definitions(
        agimus_controller_cpp
        PRIVATE AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK
    )
endif()

if(AGIMUS_CONTROLLER_RT_CHECKS)
    # PUBLIC so that tests and library agree on the Eigen configuration, but
    # build-tree only: installed consumers never inherit the checks.
    # EIGEN_NO_AUTOMATIC_RESIZING is not used: Eigen 3.4 ignores it on plain
    # assignment; a resize under the RT guard is caught as an allocation.
    # EIGEN_INITIALIZE_MATRICES_BY_NAN turns reads of never-written values
    # into NaN, so they fail the tests.
    target_compile_definitions(
        agimus_controller_cpp
        PUBLIC
            $<BUILD_INTERFACE:EIGEN_RUNTIME_NO_MALLOC>
            $<BUILD_INTERFACE:EIGEN_INITIALIZE_MATRICES_BY_NAN>
    )
    # Eigen's checks are eigen_assert: keep assertions on.
    target_compile_options(
        agimus_controller_cpp
        PUBLIC $<BUILD_INTERFACE:-UNDEBUG>
    )
endif()

# Built with NDEBUG, as examples/goal_reaching_ocp.cpp: it may create
# crocoddyl weighted-quad activations (why: examples/CMakeLists.txt).
set_source_files_properties(
    src/ocp_builders.cpp
    PROPERTIES COMPILE_OPTIONS -DNDEBUG
)

# The allocation check of the tests (doc/rt_safety.md, Harness), installed for
# the tests of downstream packages: agimus_controller_cpp::rt_check and
# agimus_controller/testing/rt_check.hpp. Static, so that the replaced
# malloc/new land in the test executable.
if(AGIMUS_CONTROLLER_RTSAN)
    set(AGIMUS_RT_COUNTING test/rt/rtsan_counting.cpp)
else()
    set(AGIMUS_RT_COUNTING test/rt/allocation_hook.cpp)
endif()
add_library(agimus_rt_check STATIC ${AGIMUS_RT_COUNTING} test/rt/rt_guard.cpp)
add_library(agimus_controller_cpp::rt_check ALIAS agimus_rt_check)
set_target_properties(
    agimus_rt_check
    PROPERTIES EXPORT_NAME rt_check POSITION_INDEPENDENT_CODE ON
)
# For the Eigen configuration of the build tree (EIGEN_RUNTIME_NO_MALLOC).
target_link_libraries(agimus_rt_check PUBLIC agimus_controller_cpp)
if(AGIMUS_CONTROLLER_RTSAN)
    # PUBLIC: every test executable gets the runtime and the macro.
    target_compile_definitions(agimus_rt_check PUBLIC AGIMUS_RTSAN)
    target_compile_options(
        agimus_rt_check
        PUBLIC -fsanitize=realtime -Wno-function-effects
    )
    target_link_options(agimus_rt_check PUBLIC -fsanitize=realtime)
endif()
jrl_target_headers(
    agimus_rt_check
    PUBLIC
    HEADERS include/agimus_controller/testing/rt_check.hpp
    BASE_DIRS include
)

if(BUILD_TESTING)
    jrl_include_ctest()
    # Examples (not installed): the tests use them.
    add_subdirectory(examples)
    add_subdirectory(test)
endif()
if(AGIMUS_CONTROLLER_BUILD_BENCHMARKS)
    add_subdirectory(benchmark)
endif()

# Installation: the targets, headers and a generated package configuration
# (find_dependency for what jrl_find_package found and the targets link).
install(FILES package.xml DESTINATION share/${PROJECT_NAME})
jrl_add_export_component(
    NAME ${PROJECT_NAME}
    TARGETS agimus_controller_cpp agimus_rt_check
)
# crocoddyl's config links OpenMP::OpenMP_CXX without looking it up.
jrl_export_package(
    CMAKE_FILES_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
    PACKAGE_CONFIG_EXTRA_CONTENT
        "include(CMakeFindDependencyMacro)\nfind_dependency(OpenMP COMPONENTS CXX)"
)
