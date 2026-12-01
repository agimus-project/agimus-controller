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

  # Same as gepetto.lib.mkFlakoboros, plus a perSystem devShell for C++.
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
            };
          };
        };
        perSystem =
          { pkgs, self', ... }:
          {
            # `nix develop .#cpp`: only what agimus_controller_cpp needs. The
            # default devShell is the whole ROS stack.
            devShells.cpp = pkgs.mkShell {
              inputsFrom = [ self'.packages.agimus-controller-cpp ];
            };
            # `nix build .#agimus-controller-cpp-rtsan`: the Rt* tests under
            # clang's RealtimeSanitizer (T9.2, doc/rt_safety.md).
            packages.agimus-controller-cpp-rtsan =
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
            # `nix develop .#py-judge`: the Python package from source, to
            # run its tests and generate the C++ golden files (T0.2, T4.1).
            devShells.py-judge = pkgs.mkShell {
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
