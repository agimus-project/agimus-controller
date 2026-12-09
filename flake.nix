{
  description = "Whole Body Model Predictive Control in the AGIMUS architecture";

  inputs.gepetto.url = "github:gepetto/nix";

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
          };
          rosOverrideAttrs = {
            agimus-controller = {
              src = lib.fileset.toSource {
                root = ./.;
                fileset = ./agimus_controller;
              };
            };
            agimus-controller-ros = {
              src = lib.fileset.toSource {
                root = ./.;
                fileset = ./agimus_controller_ros;
              };
              # gepetto/nix patches the old setup.py; ours generates into build_lib.
              postPatch = "";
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
