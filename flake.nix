{
  description = "Whole Body Model Predictive Control in the AGIMUS architecture";

  inputs.gepetto.url = "github:gepetto/nix";

  # Not merged yet (loco-3d/crocoddyl-toml PR #2): pinned by commit. Not a
  # flake input, so that it does not bring a second copy of gepetto/nix: its
  # own recipe, nix/package.nix, is built with our package set (flakoboros).
  inputs.crocoddyl-toml = {
    url = "github:loco-3d/crocoddyl-toml/a10bbfe354e33bb3d7f8e7d1aefe49f38a174069";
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
            crocoddyl-toml = inputs.crocoddyl-toml + "/nix/package.nix";
          };
          rosPackages = {
            agimus-controller-doc = ./agimus_controller_doc/default.nix;
          };
          rosOverrideAttrs = {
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
          { config, pkgs, ... }:
          {
            packages = {
              agimus-controller-doc = pkgs.callPackage ./agimus_controller_doc/default.nix {
                inherit (pkgs.rosPackages.humble) agimus-controller;
              };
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
