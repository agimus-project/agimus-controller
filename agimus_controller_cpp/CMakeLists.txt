cmake_minimum_required(VERSION 3.22)
project(agimus_controller_cpp VERSION 0.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

include(CTest) # Defines BUILD_TESTING (ON by default).
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(BUILD_SHARED_LIBS "Build shared libraries" ON)
option(
    AGIMUS_CONTROLLER_BUILD_BENCHMARKS
    "Build benchmark/bench_mpc (needs BUILD_TESTING for the fixtures). Use Release with AGIMUS_CONTROLLER_RT_CHECKS=OFF."
    OFF
)
option(
    AGIMUS_CONTROLLER_RT_CHECKS
    "Real-time checks: EIGEN_RUNTIME_NO_MALLOC, NaN-initialized Eigen objects and assertions on. Not for production or benchmarks."
    ${BUILD_TESTING}
)
option(
    AGIMUS_CONTROLLER_RTSAN
    "Build the tests with clang's RealtimeSanitizer (clang 20 or newer); run only the Rt* tests but RtHarness*. doc/rt_safety.md."
    OFF
)
option(
    AGIMUS_CONTROLLER_WITH_COLMPC
    "The colmpc types of OCP files (doc/ocp_files.md): collision residuals and exp activations."
    ON
)
option(
    AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK
    "The soft-contact types of OCP files (doc/ocp_files.md), from force_feedback_mpc."
    ON
)

if(POLICY CMP0167)
    # pinocchio and coal look Boost up through its own CMake config.
    cmake_policy(SET CMP0167 NEW)
endif()
find_package(Eigen3 REQUIRED NO_MODULE)
# No versions here (review of #360): the oldest supported versions are in
# doc/environment.md (platform matrix).
find_package(pinocchio REQUIRED)
find_package(coal REQUIRED)
# crocoddyl's config links OpenMP::OpenMP_CXX without looking it up.
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(crocoddyl REQUIRED)
# Exported by jrl-cmakemodules as crocoddyl-toml::crocoddyl-toml.
find_package(crocoddyl-toml REQUIRED)
find_package(mim_solvers REQUIRED)
if(AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK)
    find_package(force_feedback_mpc REQUIRED)
endif()
if(AGIMUS_CONTROLLER_WITH_COLMPC)
    find_package(colmpc REQUIRED)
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
    src/status.cpp
    src/trajectory_buffer.cpp
    src/trajectory_point.cpp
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
target_compile_options(agimus_controller_cpp PRIVATE -Wall -Wextra -Wpedantic)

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

# crocoddyl's ActivationModelWeightedQuad has a member only without NDEBUG
# (Arr_, crocoddyl/core/activations/weighted-quadratic.hpp), and crocoddyl and
# crocoddyl-toml are release builds. A translation unit that creates one
# without NDEBUG emits a make_shared control block that destroys Arr_; the
# process then uses that copy for crocoddyl-toml's objects too, which have no
# Arr_ (heap corruption). Create them as the libraries see them. An option,
# not a definition, so that it comes after the RT checks' -UNDEBUG.
set_source_files_properties(
    src/ocp_builders.cpp
    PROPERTIES COMPILE_OPTIONS -DNDEBUG
)

install(
    TARGETS agimus_controller_cpp
    EXPORT agimus_controller_cppTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(
    EXPORT agimus_controller_cppTargets
    NAMESPACE agimus_controller_cpp::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/agimus_controller_cpp
)
configure_package_config_file(
    cmake/agimus_controller_cppConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/agimus_controller_cppConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/agimus_controller_cpp
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/agimus_controller_cppConfigVersion.cmake
    COMPATIBILITY SameMajorVersion
)
install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/agimus_controller_cppConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/agimus_controller_cppConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/agimus_controller_cpp
)
install(FILES package.xml DESTINATION share/agimus_controller_cpp)

if(BUILD_TESTING)
    add_subdirectory(test)
endif()
if(AGIMUS_CONTROLLER_BUILD_BENCHMARKS)
    add_subdirectory(benchmark)
endif()
