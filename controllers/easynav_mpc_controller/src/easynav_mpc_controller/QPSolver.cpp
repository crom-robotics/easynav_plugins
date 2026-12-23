// Copyright 2026 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "easynav_mpc_controller/QPSolver.hpp"

#include <osqp.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

#include "QPMemory.hpp"

// OSQP 1.0 (Lyrical, Rolling) defines OSQP_API; 0.6 (Humble, Jazzy, Kilted) does not, and names
// its types, solver and matrices differently.
#ifdef OSQP_API
using QPInt = OSQPInt;
using QPFloat = OSQPFloat;
#else
using QPInt = c_int;
using QPFloat = c_float;
#endif

namespace easynav
{
namespace mpc
{

namespace
{

/// A matrix in the compressed sparse column arrays OSQP takes (it does not copy them).
struct Csc
{
  /// Reads \p m, or only its upper triangle, in the memory it has.
  void read(const Eigen::SparseMatrix<double> & m, bool upper)
  {
    rows = m.rows();
    cols = m.cols();
    x.clear();
    i.clear();
    p.clear();
    p.push_back(0);
    for (Eigen::Index col = 0; col < m.outerSize(); ++col) {
      for (Eigen::SparseMatrix<double>::InnerIterator it(m, col); it; ++it) {
        if (!upper || it.row() <= col) {
          x.push_back(it.value());
          i.push_back(it.row());
        }
      }
      p.push_back(static_cast<QPInt>(x.size()));
    }
  }

  QPInt rows {0}, cols {0};
  std::vector<QPFloat> x;
  std::vector<QPInt> i, p;
};

bool has_nan(const std::vector<double> & values)
{
  return std::any_of(values.begin(), values.end(), [](double v) {return std::isnan(v);});
}

QPStatus status_of(QPInt status)
{
  switch (status) {
    case OSQP_SOLVED:
      return QPStatus::Solved;
    case OSQP_SOLVED_INACCURATE:
    case OSQP_MAX_ITER_REACHED:
      return QPStatus::Inaccurate;
    case OSQP_PRIMAL_INFEASIBLE:
    case OSQP_PRIMAL_INFEASIBLE_INACCURATE:
      return QPStatus::Infeasible;
    default:
      return QPStatus::Failed;
  }
}

}  // namespace

void SparseAssembly::write(int rows, int cols, Eigen::SparseMatrix<double> & matrix)
{
  // By row and then by column, keeping the order of those of the same place
  auto sort = [this](const auto & from, auto & to, int size, auto key) {
      start_.assign(size + 1, 0);
      for (const auto & c : from) {
        ++start_[key(c) + 1];
      }
      for (int k = 0; k < size; ++k) {
        start_[k + 1] += start_[k];
      }
      to.resize(from.size());
      for (const auto & c : from) {
        to[start_[key(c)]++] = c;
      }
    };
  sort(coefficients_, by_row_, rows, [](const Coefficient & c) {return c.row;});
  sort(by_row_, coefficients_, cols, [](const Coefficient & c) {return c.col;});

  matrix.resize(rows, cols);
  matrix.resizeNonZeros(static_cast<Eigen::Index>(coefficients_.size()));
  int written = 0, col = 0;
  matrix.outerIndexPtr()[0] = 0;
  for (std::size_t k = 0; k < coefficients_.size(); ++k) {
    const auto & c = coefficients_[k];
    if (k > 0 && coefficients_[k - 1].row == c.row && coefficients_[k - 1].col == c.col) {
      matrix.valuePtr()[written - 1] += c.value;
      continue;
    }
    for (; col < c.col; ++col) {
      matrix.outerIndexPtr()[col + 1] = written;
    }
    matrix.innerIndexPtr()[written] = c.row;
    matrix.valuePtr()[written++] = c.value;
  }
  for (; col < cols; ++col) {
    matrix.outerIndexPtr()[col + 1] = written;
  }
  matrix.resizeNonZeros(written);
}

struct QPSolver::Workspace
{
  Csc P, A;
  std::vector<QPFloat> q, l, u;
  QPMemory memory;
};

QPSolver::QPSolver()
: workspace_(std::make_unique<Workspace>())
{
}

QPSolver::~QPSolver() = default;
QPSolver::QPSolver(QPSolver &&) noexcept = default;
QPSolver & QPSolver::operator=(QPSolver &&) noexcept = default;

bool QPSolver::is_memory_kept()
{
  return QPMemory::kUsed;
}

QPStatus QPSolver::solve(
  const QPProblem & problem, const QPSettings & settings, Eigen::VectorXd & x)
{
  const QPInt n = problem.q.size();
  const QPInt m = problem.l.size();
  if (n == 0 || problem.P.rows() != n || problem.A.cols() != n || problem.A.rows() != m ||
    static_cast<QPInt>(problem.u.size()) != m || !problem.q.allFinite() ||
    has_nan(problem.l) || has_nan(problem.u))
  {
    return QPStatus::Failed;
  }

  auto & [P, A, q, l, u, memory] = *workspace_;
  P.read(problem.P, true);
  A.read(problem.A, false);
  q.assign(problem.q.data(), problem.q.data() + n);
  l.assign(problem.l.begin(), problem.l.end());
  u.assign(problem.u.begin(), problem.u.end());
  // OSQP's infinity is 1e30
  for (QPInt k = 0; k < m; ++k) {
    l[k] = std::max<QPFloat>(l[k], -1e30);
    u[k] = std::min<QPFloat>(u[k], 1e30);
  }

  // Before OSQP works in the memory of the solver: what outlives this is not made there
  x.resize(n);
  const QPMemory::Use use(memory);
#ifdef OSQP_API
  OSQPSettings s;
  osqp_set_default_settings(&s);
  s.verbose = 0;
  s.polishing = 0;
  s.max_iter = settings.max_iterations;
  s.eps_abs = settings.eps_abs;
  s.eps_rel = settings.eps_rel;

  OSQPCscMatrix Pm {}, Am {};
  OSQPCscMatrix_set_data(&Pm, n, n, P.x.size(), P.x.data(), P.i.data(), P.p.data());
  OSQPCscMatrix_set_data(&Am, m, n, A.x.size(), A.x.data(), A.i.data(), A.p.data());

  OSQPSolver * solver = nullptr;
  if (osqp_setup(&solver, &Pm, q.data(), &Am, l.data(), u.data(), m, n, &s) != 0 || !solver) {
    osqp_cleanup(solver);
    return QPStatus::Failed;
  }
  osqp_solve(solver);
  const auto status = status_of(solver->info->status_val);
  if (status == QPStatus::Solved || status == QPStatus::Inaccurate) {
    x = Eigen::Map<const Eigen::Matrix<QPFloat, Eigen::Dynamic, 1>>(solver->solution->x, n)
      .cast<double>();
  }
  osqp_cleanup(solver);
#else
  OSQPSettings s;
  osqp_set_default_settings(&s);
  s.verbose = 0;
  s.polish = 0;
  s.max_iter = settings.max_iterations;
  s.eps_abs = settings.eps_abs;
  s.eps_rel = settings.eps_rel;

  csc Pm {static_cast<c_int>(P.x.size()), n, n, P.p.data(), P.i.data(), P.x.data(), -1};
  csc Am {static_cast<c_int>(A.x.size()), m, n, A.p.data(), A.i.data(), A.x.data(), -1};
  OSQPData data;
  data.n = n;
  data.m = m;
  data.P = &Pm;
  data.A = &Am;
  data.q = q.data();
  data.l = l.data();
  data.u = u.data();

  OSQPWorkspace * work = nullptr;
  if (osqp_setup(&work, &data, &s) != 0 || !work) {
    osqp_cleanup(work);
    return QPStatus::Failed;
  }
  osqp_solve(work);
  const auto status = status_of(work->info->status_val);
  if (status == QPStatus::Solved || status == QPStatus::Inaccurate) {
    x = Eigen::Map<const Eigen::Matrix<QPFloat, Eigen::Dynamic, 1>>(work->solution->x, n)
      .cast<double>();
  }
  osqp_cleanup(work);
#endif
  if ((status == QPStatus::Solved || status == QPStatus::Inaccurate) && !x.allFinite()) {
    return QPStatus::Failed;
  }
  return status;
}

QPStatus solve_qp(const QPProblem & problem, const QPSettings & settings, Eigen::VectorXd & x)
{
  return QPSolver().solve(problem, settings, x);
}

}  // namespace mpc
}  // namespace easynav
