// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <limits>
#include <vector>

namespace event_detector_recording_trigger_plugin {
namespace shadow_mode {

/**
 * Solves the rectangular linear assignment problem (Hungarian / Kuhn-Munkres algorithm,
 * O(n^2 m) with potentials). Minimizes the total cost of the assignment.
 *
 * @param   cost  cost matrix [rows][cols], all rows must have equal length
 *
 * @return  assignment[row] = assigned column, or -1 if the row is unassigned (rows > cols)
 */
inline std::vector<int> solveAssignment(const std::vector<std::vector<double>>& cost) {
  const int n = static_cast<int>(cost.size());
  if (n == 0) return {};
  const int m = static_cast<int>(cost[0].size());
  if (m == 0) return std::vector<int>(n, -1);

  // the algorithm below requires rows <= cols; solve the transposed problem otherwise
  if (n > m) {
    std::vector<std::vector<double>> transposed(m, std::vector<double>(n));
    for (int i = 0; i < n; ++i)
      for (int j = 0; j < m; ++j) transposed[j][i] = cost[i][j];
    const std::vector<int> col_assignment = solveAssignment(transposed);
    std::vector<int> assignment(n, -1);
    for (int j = 0; j < m; ++j)
      if (col_assignment[j] >= 0) assignment[col_assignment[j]] = j;
    return assignment;
  }

  // 1-indexed potentials u (rows), v (cols); p[j] = row assigned to column j
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> u(n + 1, 0.0), v(m + 1, 0.0);
  std::vector<int> p(m + 1, 0), way(m + 1, 0);
  for (int i = 1; i <= n; ++i) {
    p[0] = i;
    int j0 = 0;
    std::vector<double> minv(m + 1, inf);
    std::vector<bool> used(m + 1, false);
    do {
      used[j0] = true;
      const int i0 = p[j0];
      double delta = inf;
      int j1 = 0;
      for (int j = 1; j <= m; ++j) {
        if (used[j]) continue;
        const double cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
        if (cur < minv[j]) {
          minv[j] = cur;
          way[j] = j0;
        }
        if (minv[j] < delta) {
          delta = minv[j];
          j1 = j;
        }
      }
      for (int j = 0; j <= m; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);
    do {
      const int j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0);
  }

  std::vector<int> assignment(n, -1);
  for (int j = 1; j <= m; ++j)
    if (p[j] != 0) assignment[p[j] - 1] = j - 1;
  return assignment;
}

}  // namespace shadow_mode
}  // namespace event_detector_recording_trigger_plugin
