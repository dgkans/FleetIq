#include "fleet_core/assignment.hpp"

#include <algorithm>
#include <limits>

namespace fleet_core {
namespace {

std::size_t columns(const CostMatrix& cost) {
  const std::size_t m = cost.empty() ? 0 : cost.front().size();
  for (const auto& row : cost) {
    if (row.size() != m) throw InvalidInput("ragged cost matrix");
    for (std::int64_t c : row)
      if (c < 0) throw InvalidInput("negative cost");
  }
  return m;
}

Assignment score(const CostMatrix& cost, std::vector<int> job_of_robot) {
  Assignment out;
  out.job_of_robot = std::move(job_of_robot);
  for (std::size_t r = 0; r < cost.size(); ++r) {
    const int j = out.job_of_robot[r];
    if (j < 0) continue;
    ++out.matched;
    out.cost += cost[r][static_cast<std::size_t>(j)];
  }
  return out;
}

}  // namespace

CostMatrix buildCostMatrix(const Graph& graph, const std::vector<Robot>& robots,
                           const std::vector<Job>& jobs, CostUnit unit) {
  auto distances = [&](VertexId v) {
    return unit == CostUnit::kHops ? graph.hopsFrom(v) : graph.millimetresFrom(v);
  };
  std::vector<std::int64_t> service;
  for (const Job& j : jobs)
    service.push_back(distances(j.pickup)[static_cast<std::size_t>(j.dropoff)]);
  CostMatrix cost;
  for (const Robot& r : robots) {
    const auto reach = distances(r.at);
    std::vector<std::int64_t> row;
    for (std::size_t j = 0; j < jobs.size(); ++j) {
      const std::int64_t approach = reach[static_cast<std::size_t>(jobs[j].pickup)];
      row.push_back(approach == kUnreachable || service[j] == kUnreachable ? kUnreachable
                                                                          : approach + service[j]);
    }
    cost.push_back(std::move(row));
  }
  return cost;
}

Assignment assignGreedy(const CostMatrix& cost) {
  const std::size_t m = columns(cost);
  std::vector<char> taken(m, 0);
  std::vector<int> job_of_robot(cost.size(), -1);
  for (std::size_t r = 0; r < cost.size(); ++r) {
    std::int64_t best = kUnreachable;
    for (std::size_t j = 0; j < m; ++j) {
      if (taken[j] || cost[r][j] >= best) continue;
      best = cost[r][j];
      job_of_robot[r] = static_cast<int>(j);
    }
    if (job_of_robot[r] >= 0) taken[static_cast<std::size_t>(job_of_robot[r])] = 1;
  }
  return score(cost, std::move(job_of_robot));
}

Assignment assignHungarian(const CostMatrix& cost) {
  const std::size_t rows = cost.size(), cols = columns(cost);
  const std::size_t n = std::max(rows, cols);
  if (n == 0) return {};
  // A forbidden or dummy pair must cost more than any complete set of real pairs.
  std::int64_t largest = 0;
  for (const auto& row : cost)
    for (std::int64_t c : row)
      if (c != kUnreachable) largest = std::max(largest, c);
  const auto size = static_cast<std::int64_t>(n);
  if (largest > (std::numeric_limits<std::int64_t>::max() / 16) / (size * size + 1))
    throw InvalidInput("costs too large");
  const std::int64_t penalty = largest * size + 1;
  auto at = [&](std::size_t r, std::size_t c) {
    return r < rows && c < cols && cost[r][c] != kUnreachable ? cost[r][c] : penalty;
  };

  constexpr std::int64_t kInf = std::numeric_limits<std::int64_t>::max() / 4;
  std::vector<std::int64_t> u(n + 1, 0), v(n + 1, 0);
  std::vector<std::size_t> row_of(n + 1, 0), previous(n + 1, 0);  // 1-based; 0 = virtual
  for (std::size_t r = 1; r <= n; ++r) {
    row_of[0] = r;
    std::size_t column = 0;
    std::vector<std::int64_t> slack(n + 1, kInf);
    std::vector<char> used(n + 1, 0);
    do {
      used[column] = 1;
      const std::size_t row = row_of[column];
      std::int64_t delta = kInf;
      std::size_t next = 0;
      for (std::size_t c = 1; c <= n; ++c) {
        if (used[c]) continue;
        const std::int64_t reduced = at(row - 1, c - 1) - u[row] - v[c];
        if (reduced < slack[c]) {
          slack[c] = reduced;
          previous[c] = column;
        }
        if (slack[c] < delta) {
          delta = slack[c];
          next = c;
        }
      }
      for (std::size_t c = 0; c <= n; ++c) {
        if (used[c]) {
          u[row_of[c]] += delta;
          v[c] -= delta;
        } else {
          slack[c] -= delta;
        }
      }
      column = next;
    } while (row_of[column] != 0);
    while (column != 0) {
      row_of[column] = row_of[previous[column]];
      column = previous[column];
    }
  }
  std::vector<int> job_of_robot(rows, -1);
  for (std::size_t c = 1; c <= n; ++c) {
    const std::size_t r = row_of[c] - 1;
    if (r < rows && c - 1 < cols && cost[r][c - 1] != kUnreachable)
      job_of_robot[r] = static_cast<int>(c - 1);
  }
  return score(cost, std::move(job_of_robot));
}

Assignment assignBruteForce(const CostMatrix& cost) {
  const std::size_t rows = cost.size(), cols = columns(cost);
  Assignment best;
  best.job_of_robot.assign(rows, -1);
  std::vector<int> current(rows, -1);
  std::vector<char> taken(cols, 0);
  auto recurse = [&](auto&& self, std::size_t r) -> void {
    if (r == rows) {
      Assignment candidate = score(cost, current);
      if (candidate.matched > best.matched ||
          (candidate.matched == best.matched && candidate.cost < best.cost))
        best = std::move(candidate);
      return;
    }
    self(self, r + 1);
    for (std::size_t j = 0; j < cols; ++j) {
      if (taken[j] || cost[r][j] == kUnreachable) continue;
      taken[j] = 1;
      current[r] = static_cast<int>(j);
      self(self, r + 1);
      current[r] = -1;
      taken[j] = 0;
    }
  };
  recurse(recurse, 0);
  return best;
}

}  // namespace fleet_core
