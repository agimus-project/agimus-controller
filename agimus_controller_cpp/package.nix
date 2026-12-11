{
  lib,
  stdenv,
  callPackage,
  cmake,
  coal,
  colmpc,
  crocoddyl,
  crocoddyl-toml,
  doctest,
  eigen,
  example-robot-data,
  force-feedback-mpc,
  jrl-cmakemodules,
  mim-solvers,
  pinocchio,
  python3,
  tomlplusplus,
}:

stdenv.mkDerivation (finalAttrs: {
  pname = "agimus-controller-cpp";
  version = "0.0.0";

  src = lib.fileset.toSource {
    root = ./.;
    fileset = lib.fileset.unions [
      ./CMakeLists.txt
      ./examples
      ./include
      ./package.xml
      ./schemas
      ./src
      ./test
    ];
  };

  nativeBuildInputs = [ cmake ];
  buildInputs = [
    jrl-cmakemodules
    # Temporary: remove when colmpc#209 is released (nix/colmpc-extra-headers.nix).
    # Headers only, used by our sources and tests, not by our installed headers.
    (callPackage ./nix/colmpc-extra-headers.nix { })
  ];
  propagatedBuildInputs = [
    coal
    colmpc # find_dependency in the installed config of a static build
    crocoddyl
    crocoddyl-toml
    eigen
    force-feedback-mpc # find_dependency in the installed config of a static build
    mim-solvers
    pinocchio
  ];
  checkInputs = [
    doctest
    example-robot-data
    tomlplusplus # test/python_data fixtures
  ];
  nativeCheckInputs = [ python3 ]; # test/check_rt_coverage.py

  # Configuration B of doc/rt_safety.md: optimised, with debug info and the
  # RT checks (on by default when tests are built).
  cmakeBuildType = "RelWithDebInfo";
  cmakeFlags = [
    (lib.cmakeBool "BUILD_TESTING" finalAttrs.finalPackage.doCheck)
    (lib.cmakeFeature "CMAKE_CXX_FLAGS_RELWITHDEBINFO" "-O3 -g")
  ];

  doCheck = true;

  strictDeps = true;
  __structuredAttrs = true;

  meta = {
    description = "Real-time C++ port of agimus_controller";
    homepage = "https://github.com/agimus-project/agimus-controller";
    license = lib.licenses.bsd3;
    platforms = lib.platforms.unix;
  };
})
