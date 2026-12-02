cmake_minimum_required(VERSION 3.22)
project(agimus_ros2_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(agimus_controller_cpp REQUIRED)
find_package(agimus_msgs REQUIRED)
find_package(linear_feedback_controller_msgs REQUIRED)
find_package(control_toolbox REQUIRED)
find_package(controller_interface REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

generate_parameter_library(
    agimus_ros2_control_parameters
    src/agimus_controller_parameters.yaml
)

add_library(
    agimus_ros2_control
    SHARED
    src/agimus_controller.cpp
    src/conversions.cpp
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
        control_toolbox::control_toolbox
        controller_interface::controller_interface
        pluginlib::pluginlib
        rclcpp_lifecycle::rclcpp_lifecycle
)
ament_target_dependencies(
    agimus_ros2_control
    PUBLIC
    agimus_msgs
    linear_feedback_controller_msgs
)

pluginlib_export_plugin_description_file(
    controller_interface
    agimus_ros2_control.xml
)
install(TARGETS agimus_ros2_control LIBRARY DESTINATION lib)

if(BUILD_TESTING)
    find_package(ament_cmake_gmock REQUIRED)
    find_package(controller_manager REQUIRED)
    find_package(tf2_eigen REQUIRED)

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
endif()

ament_package()
