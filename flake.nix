{
  description = "Whole Body Model Predictive Control in the AGIMUS architecture";

  inputs = {
    gepetto.url = "github:gepetto/nix";
    # shortcut: colmpc 1.1.0 installs the headers of colmpc#209 that 0.4.0
    # lacks; remove once gepetto/nix has it (Gepetto/gazebros2nix#289).
    colmpc = {
      url = "github:agimus-project/colmpc/v1.1.0";
      flake = false;
    };
    # Ahead of gepetto/nix (user ruling, 2026-12-01): mim_solvers devel (CSQP
    # real-time and symmetric Riccati work, unreleased), locked by flake.lock;
    # `nix flake update mim-solvers` follows it. Back to gepetto/nix's version
    # once it has them.
    mim-solvers = {
      url = "github:machines-in-motion/mim_solvers/devel";
      flake = false;
    };
  };

  # LFC with chained_control (loco-3d/linear-feedback-controller, not merged
  # yet): pinned by commit on the fork, for agimus_ros2_control's chained-mode
  # test.
  inputs.linear-feedback-controller = {
    url = "github:MaximilienNaveau/linear-feedback-controller/72dc8d3801d903b7a57ff6c121c309c74e4d0ef3";
    flake = false;
  };

  # Same as gepetto.lib.mkFlakoboros, plus a perSystem devShell for Python.
  outputs =
    inputs:
    inputs.gepetto.inputs.flake-parts.lib.mkFlake { inherit inputs; } (
      { lib, ... }:
      {
        systems = import inputs.gepetto.inputs.systems;
        imports = [ inputs.gepetto.flakeModule ];
        flakoboros = {
          packages = {
            agimus-controller-cpp = ./agimus_controller_cpp/package.nix;
          };
          rosPackages = {
            agimus-controller-doc = ./agimus_controller_doc/default.nix;
            agimus-ros2-control = ./agimus_ros2_control/package.nix;
          };
          # The Python packages derive from these, so they follow.
          overrideAttrs = {
            colmpc = {
              version = "1.1.0";
              src = inputs.colmpc;
            };
            mim-solvers = {
              # 0.3.0-unstable-YYYY-MM-DD of the locked commit
              version =
                let
                  d = inputs.mim-solvers.lastModifiedDate;
                in
                "0.3.0-unstable-${builtins.substring 0 4 d}-${builtins.substring 4 2 d}-${builtins.substring 6 2 d}";
              src = inputs.mim-solvers;
            };
          };
          # colmpc 1.1.0 runs its examples as unit tests
          pyOverrideAttrs.colmpc =
            { drv-prev, python-final, ... }:
            {
              checkInputs = drv-prev.checkInputs ++ [
                python-final.meshcat
                python-final.pyyaml
                python-final.tkinter
              ];
            };
          rosOverrideAttrs = {
            linear-feedback-controller =
              { pkgs-final, drv-prev, ... }:
              {
                src = inputs.linear-feedback-controller;
                # As LFC's own flake (5f75ad0): its ROS test logs in $HOME and
                # loads the RMW and type supports at run time; without this it
                # fails on "failed to load any RMW implementations".
                nativeCheckInputs = (drv-prev.nativeCheckInputs or [ ]) ++ [
                  pkgs-final.writableTmpDirAsHomeHook
                ];
                preCheck = (drv-prev.preCheck or "") + ''
                  export LD_LIBRARY_PATH="''${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}''${AMENT_PREFIX_PATH//://lib:}/lib"
                '';
              };
            agimus-controller =
              { drv-prev, ros-final, ... }:
              {
                src = lib.fileset.toSource {
                  root = ./.;
                  fileset = ./agimus_controller;
                };
                # The force-feedback OCP imports it; it has no rosdep key.
                propagatedBuildInputs = drv-prev.propagatedBuildInputs ++ [
                  ros-final.python3Packages.force-feedback-mpc
                ];
              };
            agimus-controller-ros =
              { drv-prev, ros-final, ... }:
              {
                src = lib.fileset.toSource {
                  root = ./.;
                  fileset = ./agimus_controller_ros;
                };
                # gepetto/nix patches an older setup.py.
                postPatch = "";
                # Run-time dependencies missing from the released package.xml.
                propagatedBuildInputs = drv-prev.propagatedBuildInputs ++ [
                  ros-final.generate-parameter-library-py
                  ros-final.python3Packages.matplotlib
                  ros-final.resource-retriever
                  ros-final.rosbag2-py
                  ros-final.tf2-ros-py
                  ros-final.visualization-msgs
                ];
              };
          };
        };
        perSystem =
          {
            config,
            pkgs,
            self',
            ...
          }:
          {
            packages = {
              agimus-controller-doc = pkgs.callPackage ./agimus_controller_doc/default.nix {
                inherit (pkgs.rosPackages.humble) agimus-controller;
              };
              # `nix build .#agimus-controller-cpp-rtsan`: the Rt* tests under
              # clang's RealtimeSanitizer (T9.2, doc/rt_safety.md).
              agimus-controller-cpp-rtsan =
                (self'.packages.agimus-controller-cpp.override {
                  stdenv = pkgs.llvmPackages_20.stdenv;
                }).overrideAttrs
                  (old: {
                    pname = "agimus-controller-cpp-rtsan";
                    # clang's OpenMP runtime; it also serves the GOMP_* calls of the
                    # GCC-built libraries.
                    buildInputs = old.buildInputs ++ [ pkgs.llvmPackages_20.openmp ];
                    # llvm-symbolizer: readable reports, and the suppressions match names.
                    nativeCheckInputs = old.nativeCheckInputs ++ [ pkgs.llvmPackages_20.llvm ];
                    cmakeFlags = old.cmakeFlags ++ [ (lib.cmakeBool "AGIMUS_CONTROLLER_RTSAN" true) ];
                    checkPhase = ''
                      runHook preCheck
                      ctest --output-on-failure -R '^Rt' -E '^RtHarness'
                      runHook postCheck
                    '';
                  });
            };
            checks = {
              # Build packages during nix flake check
              inherit (config.packages) agimus-controller-doc;
            };
            # `nix develop .#py-dev-agimus-controller`: a shell with the Python
            # agimus_controller package from source and its Python dependencies,
            # to run its tests and regenerate the Python data of the C++ tests
            # (agimus_controller_cpp/test/python_data).
            devShells.py-dev-agimus-controller = pkgs.mkShell {
              packages = [
                (pkgs.python3.withPackages (ps: [
                  ps.coal
                  ps.colmpc
                  ps.crocoddyl
                  ps.example-robot-data
                  ps.force-feedback-mpc
                  ps.mim-solvers
                  ps.numpy
                  ps.pinocchio
                  ps.pytest
                  ps.pyyaml
                  ps.tomli-w
                ]))
              ];
              shellHook = ''
                export PYTHONPATH="$PWD/agimus_controller''${PYTHONPATH:+:$PYTHONPATH}"
              '';
            };
          };
      }
    );
}
