{
  lib,
  buildRosPackage,

  agimus-controller-cpp,
  agimus-msgs,
  ament-cmake,
  ament-index-cpp,
  builtin-interfaces,
  control-toolbox,
  controller-interface,
  force-feedback-mpc,
  generate-parameter-library,
  geometry-msgs,
  jrl-cmakemodules,
  linear-feedback-controller-msgs,
  pluginlib,
  rclcpp-lifecycle,
  realtime-tools,
  std-msgs,
  tf2,
  tf2-ros,

  ament-cmake-gmock,
  controller-manager,
  example-robot-data,
  linear-feedback-controller,
  rcl-logging-spdlog,
  tf2-eigen,
  writableTmpDirAsHomeHook,
}:
buildRosPackage rec {
  pname = "ros-${controller-interface.rosDistro}-agimus-ros2-control";
  version = "0.0.0";

  src = lib.fileset.toSource {
    root = ./.;
    fileset = lib.fileset.unions [
      ./CMakeLists.txt
      ./agimus_ros2_control.xml
      ./agimus_ros2_control_humble.xml
      ./config
      ./include
      ./package.xml
      ./src
      ./test
    ];
  };

  __structuredAttrs = true;
  strictDeps = true;

  buildType = "ament_cmake";

  nativeBuildInputs = [
    ament-cmake
    generate-parameter-library
  ];
  buildInputs = [ jrl-cmakemodules ];
  propagatedBuildInputs = [
    agimus-controller-cpp
    agimus-msgs
    ament-index-cpp
    builtin-interfaces
    control-toolbox
    controller-interface
    force-feedback-mpc
    generate-parameter-library
    geometry-msgs
    linear-feedback-controller-msgs
    pluginlib
    rclcpp-lifecycle
    realtime-tools
    std-msgs
    tf2
    tf2-ros
  ];

  # pluginlib finds the controller through the installed ament index only.
  doInstallCheck = true;
  cmakeFlags = [ (lib.cmakeBool "BUILD_TESTING" doInstallCheck) ];
  installCheckInputs = [
    ament-cmake-gmock
    controller-manager
    example-robot-data
    linear-feedback-controller
    tf2-eigen
  ];
  nativeInstallCheckInputs = [ writableTmpDirAsHomeHook ];
  installCheckPhase = ''
    runHook preInstallCheck
    # rcl_logging_implementation (rolling) dlopens it: no RPATH to it.
    export LD_LIBRARY_PATH="${lib.getLib rcl-logging-spdlog}/lib''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    AMENT_PREFIX_PATH="$out:$AMENT_PREFIX_PATH" ctest --output-on-failure --no-tests=error
    runHook postInstallCheck
  '';

  meta = {
    description = "ros2_control controller running the agimus_controller_cpp MPC";
    homepage = "https://github.com/agimus-project/agimus-controller";
    license = lib.licenses.bsd3;
    platforms = lib.platforms.linux;
  };
}
