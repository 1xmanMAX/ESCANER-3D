// En lugar del de COLMAP, que usa CHOLMOD supernodal (GPL): el mismo respaldo que él ya trae, el LDLT de Eigen (MPL-2.0).
#pragma once
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

namespace colmap {
class SparseCholeskyWithFallbackSolver {
 public:
  bool Compute(const Eigen::SparseMatrix<double>& A) { ldlt_.compute(A); return ldlt_.info() == Eigen::Success; }
  void AnalyzePattern(const Eigen::SparseMatrix<double>& A) { ldlt_.analyzePattern(A); }
  bool Factorize(const Eigen::SparseMatrix<double>& A) { ldlt_.factorize(A); return ldlt_.info() == Eigen::Success; }
  bool Solve(const Eigen::VectorXd& b, Eigen::VectorXd* x) const { *x = ldlt_.solve(b); return ldlt_.info() == Eigen::Success; }

 private:
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt_;
};
}  // namespace colmap
