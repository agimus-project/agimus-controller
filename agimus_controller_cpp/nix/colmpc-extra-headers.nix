# Temporary: remove when colmpc#209 is released.
#
# colmpc 0.4.0 does not install the headers of colmpc::StateMultibody, its
# free forward dynamics and ResidualDistanceCollision2 (missing from its CMake
# header list), and data/geometry-data.hpp has no include guard. Both are
# fixed upstream in agimus-project/colmpc#209. This copies those headers from
# the source of the same colmpc package, with the include guard patch, into
# $out/include/colmpc. colmpc itself is not rebuilt.
{
  colmpc,
  stdenvNoCC,
}:

stdenvNoCC.mkDerivation {
  pname = "colmpc-extra-headers";
  inherit (colmpc) version src;

  patches = [ ./colmpc-geometry-data-include-guard.patch ];

  dontConfigure = true;
  dontBuild = true;
  installPhase = ''
    runHook preInstall
    mkdir -p $out/include/colmpc/data
    for f in multibody.hpp free-fwddyn.hpp free-fwddyn.hxx \
      residual-distance-collision-2.hpp residual-distance-collision-2.hxx; do
      cp include/colmpc/$f $out/include/colmpc/
    done
    cp include/colmpc/data/geometry-data.hpp $out/include/colmpc/data/
    runHook postInstall
  '';

  meta = {
    description = "colmpc headers that colmpc ${colmpc.version} does not install (colmpc#209)";
    inherit (colmpc.meta) license platforms;
  };
}
