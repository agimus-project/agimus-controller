cmake_minimum_required(VERSION 3.22)
project(agimus_ros2_control LANGUAGES CXX)

# ament_cmake first: its uninstall target, which jrl_configure_defaults then
# keeps. jrl-cmakemodules v2 for the defaults, options and dependencies;
# ament for the tests, pluginlib and the package index (ament_package).
find_package(ament_cmake REQUIRED)
# pinocchio and coal, through agimus_controller_cpp, look Boost up through its
# own CMake config (as agimus_controller_cpp/CMakeLists.txt).
set(CMAKE_POLICY_DEFAULT_CMP0167 NEW)
find_package(jrl-cmakemodules REQUIRED CONFIG)
jrl_configure_defaults()

jrl_option(BUILD_TESTING "Build unit tests" ON)

# No versions here (review of #360).
jrl_find_package(
    agimus_controller_cpp
    CONFIG
    REQUIRED
    EXPECTED_TARGETS agimus_controller_cpp::agimus_controller_cpp
)
jrl_find_package(agimus_msgs REQUIRED)
jrl_find_package(ament_index_cpp REQUIRED)
jrl_find_package(builtin_interfaces REQUIRED)
jrl_find_package(linear_feedback_controller_msgs REQUIRED)
jrl_find_package(control_toolbox REQUIRED)
jrl_find_package(controller_interface REQUIRED)
jrl_find_package(force_feedback_mpc REQUIRED)
jrl_find_package(generate_parameter_library REQUIRED)
jrl_find_package(geometry_msgs REQUIRED)
jrl_find_package(pluginlib REQUIRED)
jrl_find_package(rclcpp_lifecycle REQUIRED)
jrl_find_package(realtime_tools REQUIRED)
jrl_find_package(std_msgs REQUIRED)
jrl_find_package(tf2 REQUIRED)
jrl_find_package(tf2_ros REQUIRED)

generate_parameter_library(
    agimus_ros2_control_parameters
    src/agimus_controller_parameters.yaml
)

add_library(
    agimus_ros2_control
    SHARED
    src/agimus_controller.cpp
    src/agimus_controller_configure.cpp
    src/conversions.cpp
    src/input_slots.cpp
    src/inputs.cpp
    src/mpc_core.cpp
    src/state_reader.cpp
)
target_include_directories(
    agimus_ros2_control
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(
    agimus_ros2_control
    PUBLIC
        agimus_controller_cpp::agimus_controller_cpp
        agimus_ros2_control_parameters
        ament_index_cpp::ament_index_cpp
        control_toolbox::control_toolbox
        controller_interface::controller_interface
        force_feedback_mpc::force_feedback_mpc
        pluginlib::pluginlib
        rclcpp_lifecycle::rclcpp_lifecycle
        realtime_tools::realtime_tools
)
ament_target_dependencies(
    agimus_ros2_control
    PUBLIC
    agimus_msgs
    builtin_interfaces
    geometry_msgs
    linear_feedback_controller_msgs
    std_msgs
    tf2
    tf2_ros
)

# Humble: the controller is chainable (agimus_controller.hpp).
if(controller_interface_VERSION VERSION_LESS 4)
    pluginlib_export_plugin_description_file(
        controller_interface
        agimus_ros2_control_humble.xml
    )
else()
    pluginlib_export_plugin_description_file(
        controller_interface
        agimus_ros2_control.xml
    )
endif()
install(TARGETS agimus_ros2_control LIBRARY DESTINATION lib)
# The example: its OCP file is the one the tests use.
install(
    FILES config/agimus_controller.yaml test/resources/goal_reaching.toml
    DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
    jrl_find_package(ament_cmake_gmock REQUIRED)
    jrl_find_package(controller_manager REQUIRED)
    jrl_find_package(tf2_eigen REQUIRED)

    # pluginlib finds the controller in the install prefix: run after install.
    ament_add_gmock(
        test_load_agimus_controller
        test/test_load_agimus_controller.cpp
    )
    target_compile_definitions(
        test_load_agimus_controller
        PRIVATE
            PARAMS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/test/agimus_controller_params.yaml"
    )
    target_link_libraries(
        test_load_agimus_controller
        controller_manager::controller_manager
    )

    ament_add_gmock(test_conversions test/test_conversions.cpp)
    target_link_libraries(test_conversions agimus_ros2_control)
    ament_target_dependencies(test_conversions tf2_eigen)

    ament_add_gmock(test_state_reader test/test_state_reader.cpp)
    target_link_libraries(test_state_reader agimus_ros2_control)

    # The allocation check of agimus_controller_cpp's tests.
    ament_add_gmock(test_input_slots test/test_input_slots.cpp)
    target_link_libraries(
        test_input_slots
        agimus_ros2_control
        agimus_controller_cpp::rt_check
    )

    # example-robot-data's config only provides its include directory: the
    # models are in <prefix>/share/example-robot-data.
    jrl_find_package(example-robot-data REQUIRED)
    get_filename_component(
        EXAMPLE_ROBOT_DATA_DIR
        "${example-robot-data_INCLUDE_DIRS}/../share/example-robot-data"
        ABSOLUTE
    )
    # One executable in several sources: each under 2 GB of compile memory.
    ament_add_gmock(
        test_agimus_controller
        test/controller_access.cpp
        test/controller_rig.cpp
        test/reference_mpc.cpp
        test/test_configure.cpp
        test/test_force_feedback.cpp
        test/test_debug_topics.cpp
        test/test_poses.cpp
        test/test_realtime_loop.cpp
        TIMEOUT 300
    )
    target_compile_definitions(
        test_agimus_controller
        PRIVATE
            EXAMPLE_ROBOT_DATA_DIR="${EXAMPLE_ROBOT_DATA_DIR}"
            TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/resources"
            EXAMPLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/agimus_controller.yaml"
    )
    target_link_libraries(
        test_agimus_controller
        agimus_ros2_control
        agimus_controller_cpp::rt_check
    )

    ament_add_gmock(test_triple_buffer test/test_triple_buffer.cpp)
    target_link_libraries(test_triple_buffer agimus_ros2_control)

    # A controller manager with LFC (chained_control) and its
    # JointStateEstimator, loaded by pluginlib: run after install, as
    # test_load_agimus_controller.
    ament_add_gmock(
        test_chained_lfc
        test/chain_rig.cpp
        test/reference_mpc.cpp
        test/test_chained_lfc.cpp
        TIMEOUT 300
    )
    target_compile_definitions(
        test_chained_lfc
        PRIVATE
            EXAMPLE_ROBOT_DATA_DIR="${EXAMPLE_ROBOT_DATA_DIR}"
            TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/resources"
    )
    target_link_libraries(
        test_chained_lfc
        agimus_ros2_control
        agimus_controller_cpp::rt_check
        controller_manager::controller_manager
    )
    # Its descriptions and mpc_input would reach test_agimus_controller.
    set_tests_properties(test_chained_lfc PROPERTIES RUN_SERIAL TRUE)
endif()

ament_package()
