// colmpc's StateMultibody for double. colmpc's header declares this
// instantiation `extern` and colmpc defines it only in its Python module
// (colmpc is header-only for C++): define it here, once for the library and
// its users. Its own translation unit, apart from the dynamics, built with
// -g1 (CMakeLists.txt): with full debug information it needs over 2 GB of
// compile RAM at -O3 -g (R6).
#include <colmpc/multibody.hpp>

// crocoddyl's library has its StateMultibody for double: do not compile it
// again here.
namespace crocoddyl {
extern template class StateMultibodyTpl<double>;
}  // namespace crocoddyl

namespace colmpc {
template class StateMultibodyTpl<double>;
}  // namespace colmpc
