// Expose the same precomputed six-joint inequalities as the Python adapters.
// TOPPRA performs the interpolation conversion and the solve.
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>

#include <memory>
#include <stdexcept>
#include <toppra/constraint.hpp>
#include <utility>

namespace {
using namespace toppra;

class JointLimits final : public LinearConstraint {
 public:
  JointLimits(Matrix qs, Matrix qss, Vector xmax, double acceleration)
      : LinearConstraint(12, 6, true, false, true),
        qs_(std::move(qs)),
        qss_(std::move(qss)),
        xmax_(std::move(xmax)),
        acceleration_(acceleration) {
    discretizationType(Interpolation);
  }

 private:
  void computeParams_impl(const GeometricPath&, const Vector& grid, Vectors& a,
                          Vectors& b, Vectors& c, Matrices& F, Vectors& g,
                          Bounds&, Bounds& x) override {
    const auto n = grid.size();
    if (qs_.rows() != 6 || qss_.rows() != 6 || qs_.cols() != n ||
        qss_.cols() != n || xmax_.size() != n)
      throw std::invalid_argument(
          "Expected six joint coefficients and a speed bound per grid point");
    F[0].topRows(6).setIdentity();
    F[0].bottomRows(6) = -F[0].topRows(6);
    g[0].setConstant(acceleration_);
    for (Eigen::Index i = 0; i < n; ++i) {
      a[i] = qs_.col(i);
      b[i] = qss_.col(i);
      c[i].setZero();
      x[i] << 0, xmax_[i];
    }
  }

  Matrix qs_, qss_;
  Vector xmax_;
  double acceleration_;
};
}  // namespace

PYBIND11_MODULE(ur5e_constraints, module) {
  pybind11::class_<JointLimits, toppra::LinearConstraint,
                   std::shared_ptr<JointLimits>>(module, "JointLimits")
      .def(pybind11::init<toppra::Matrix, toppra::Matrix, toppra::Vector,
                          double>());
}
