// I3: shortens a planner path by replacing runs of vertices with straight segments that are free on
// the map the robot was planned on. Deterministic, so the same planner path always gives the same result.
#ifndef MULTI_SHORTCUT_H
#define MULTI_SHORTCUT_H

#include <Eigen/Eigen>
#include <cmath>
#include <limits>
#include <vector>

namespace multi
{
  // Whether every point of the segment a-b lies in a free cell of an XY grid. Visits exactly the
  // cells the segment passes through (Amanatides-Woo with the true direction); where it passes
  // through a grid corner, both side cells must be free too. free(ix, iy) tells one cell.
  //
  // Not OccMap::isSegmentValid: its ray steps along the difference of the end cell indices, not
  // along the segment, so on a long segment it can miss cells the segment crosses. The planner's
  // edges are short, so it keeps using that check; a shortcut can be tens of metres long.
  template <typename CellFree>
  bool segmentFreeXY(const Eigen::Vector2d &a, const Eigen::Vector2d &b, const Eigen::Vector2d &origin, double res, CellFree free)
  {
    const Eigen::Vector2d p = (a - origin) / res, q = (b - origin) / res, d = q - p;
    int x = static_cast<int>(std::floor(p.x())), y = static_cast<int>(std::floor(p.y()));
    const int ex = static_cast<int>(std::floor(q.x())), ey = static_cast<int>(std::floor(q.y()));
    if (!free(x, y))
      return false;
    const double inf = std::numeric_limits<double>::infinity();
    const int sx = d.x() > 0 ? 1 : (d.x() < 0 ? -1 : 0), sy = d.y() > 0 ? 1 : (d.y() < 0 ? -1 : 0);
    const double tdx = sx ? 1.0 / std::abs(d.x()) : inf, tdy = sy ? 1.0 / std::abs(d.y()) : inf;
    double tmx = sx > 0 ? (x + 1 - p.x()) * tdx : (sx < 0 ? (p.x() - x) * tdx : inf);
    double tmy = sy > 0 ? (y + 1 - p.y()) * tdy : (sy < 0 ? (p.y() - y) * tdy : inf);
    const double eps = 1e-9;
    for (int steps = std::abs(ex - x) + std::abs(ey - y) + 2; (x != ex || y != ey) && steps > 0; --steps)
    {
      if (std::min(tmx, tmy) > 1.0 + eps)
        break; // rounding: the end is already reached
      if (std::abs(tmx - tmy) <= eps)
      {
        if (!free(x + sx, y) || !free(x, y + sy))
          return false;
        x += sx;
        y += sy;
        tmx += tdx;
        tmy += tdy;
      }
      else if (tmx < tmy)
      {
        x += sx;
        tmx += tdx;
      }
      else
      {
        y += sy;
        tmy += tdy;
      }
      if (!free(x, y))
        return false;
    }
    return free(ex, ey);
  }

  struct ShortcutStats
  {
    int passes = 0;      // passes that removed at least one vertex
    long checks = 0;     // segment checks made
  };

  // Greedy forward shortcut: from each kept vertex, jump to the farthest later vertex that it sees,
  // looking at most `max_fail` vertices past the last one it saw. A failure does not end the scan
  // at once, because a segment that clips a corner can fail while a longer one passes.
  // Repeated until a pass removes nothing, at most `max_passes` times.
  // valid(cur, i, k) must say whether the straight segment cur[i]-cur[k] may replace cur[i..k],
  // where cur is the path of the current pass.
  template <typename ReplaceValid>
  std::vector<Eigen::Vector3d> shortcutPathIndexed(const std::vector<Eigen::Vector3d> &path, ReplaceValid valid,
                                                   int max_fail = 10, int max_passes = 10, ShortcutStats *stats = nullptr)
  {
    std::vector<Eigen::Vector3d> cur = path;
    for (int pass = 0; pass < max_passes && cur.size() > 2; ++pass)
    {
      std::vector<Eigen::Vector3d> out;
      out.reserve(cur.size());
      const int n = static_cast<int>(cur.size());
      int i = 0;
      out.push_back(cur[0]);
      while (i < n - 1)
      {
        int best = i + 1; // the next vertex is always reachable: it is an edge of the path
        int fails = 0;
        for (int k = i + 2; k < n && fails <= max_fail; ++k)
        {
          if (stats)
            ++stats->checks;
          if (valid(cur, i, k))
          {
            best = k;
            fails = 0;
          }
          else
          {
            ++fails;
          }
        }
        out.push_back(cur[best]);
        i = best;
      }
      if (out.size() == cur.size())
        break;
      if (stats)
        ++stats->passes;
      cur.swap(out);
    }
    return cur;
  }

  // valid(p, q) must say whether the straight segment p-q is free; both ends are path vertices.
  template <typename SegmentValid>
  std::vector<Eigen::Vector3d> shortcutPath(const std::vector<Eigen::Vector3d> &path, SegmentValid valid,
                                            int max_fail = 10, int max_passes = 10, ShortcutStats *stats = nullptr)
  {
    return shortcutPathIndexed(
        path, [&](const std::vector<Eigen::Vector3d> &cur, int i, int k) { return valid(cur[i], cur[k]); },
        max_fail, max_passes, stats);
  }
} // namespace multi

#endif
