// Conflict zones between robot paths: the stretches where two paths run closer than D = 2r + m.
// These are what the coordination stage has to order. Nothing here depends on time or speed.
#ifndef MULTI_CONFLICT_ZONES_H
#define MULTI_CONFLICT_ZONES_H

#include "path_finder/multi/path_utils.h"

#include <cstdint>
#include <limits>
#include <unordered_map>

namespace multi
{
  struct ConflictZone
  {
    int a = 0, b = 0;                // robots, a < b
    double a_in = 0.0, a_out = 0.0;  // arc-length interval on a's path
    double b_in = 0.0, b_out = 0.0;  // arc-length interval on b's path
    double min_dist = 0.0;           // closest approach inside the zone
    int direction = 0;               // +1 same direction, -1 head-on, 0 they only cross
    bool start_a = false, goal_a = false, start_b = false, goal_b = false; // endpoint inside the zone

    bool hasEndpoint() const { return start_a || goal_a || start_b || goal_b; }
    double length() const { return 0.5 * ((a_out - a_in) + (b_out - b_in)); }
  };

  struct ZoneStats
  {
    int n_zones = 0;
    int conflict_pairs = 0;
    int endpoint_zones = 0;
    int head_on_zones = 0;
    int same_dir_zones = 0;
    double zone_length = 0.0;      // sum of the zone lengths, averaged over both paths of each zone
    double overlap_fraction = 0.0; // share of the total path length that lies in at least one zone
    double min_dist = std::numeric_limits<double>::infinity(); // closest approach over all zones
  };

  namespace detail
  {
    struct Sampled
    {
      Path2 points;
      std::vector<double> arcs;
      std::unordered_map<std::uint64_t, std::vector<int>> cells; // spatial hash, cell size D
      Eigen::Vector2d lo, hi;
      Path2 path;                  // the polyline itself, for the exact check at the vertices
      std::vector<double> varcs;   // arc length of each vertex of path
      std::vector<int> seg_lo, seg_hi; // segments a point lies on: two for a vertex, else one
      double length = 0.0;
    };

    // distance from p to the segment a-b, and where along it the closest point is (0 at a, 1 at b)
    inline double pointSegment(const Eigen::Vector2d &p, const Eigen::Vector2d &a, const Eigen::Vector2d &b, double &t)
    {
      const Eigen::Vector2d ab = b - a;
      const double l2 = ab.squaredNorm();
      t = l2 > 0.0 ? std::min(1.0, std::max(0.0, (p - a).dot(ab) / l2)) : 0.0;
      return (a + t * ab - p).norm();
    }

    inline std::uint64_t cellKey(int x, int y)
    {
      return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) | static_cast<std::uint32_t>(y);
    }

    inline Sampled sample(const Path2 &path, double D, double step)
    {
      Sampled s;
      resample(path, step, s.points, s.arcs);
      s.lo = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
      s.hi = -s.lo;
      for (size_t i = 0; i < s.points.size(); ++i)
      {
        const Eigen::Vector2d &p = s.points[i];
        s.lo = s.lo.cwiseMin(p);
        s.hi = s.hi.cwiseMax(p);
        s.cells[cellKey(static_cast<int>(std::floor(p.x() / D)), static_cast<int>(std::floor(p.y() / D)))].push_back(static_cast<int>(i));
      }

      s.path = path;
      s.varcs.assign(path.size(), 0.0);
      for (size_t k = 1; k < path.size(); ++k)
        s.varcs[k] = s.varcs[k - 1] + (path[k] - path[k - 1]).norm(); // same sums as resample
      s.length = s.varcs.empty() ? 0.0 : s.varcs.back();
      const int nseg = static_cast<int>(path.size()) - 1;
      if (nseg >= 1)
        for (double a : s.arcs)
        {
          int k = static_cast<int>(std::upper_bound(s.varcs.begin(), s.varcs.end(), a + 1e-9) - s.varcs.begin()) - 1;
          k = std::max(0, std::min(k, nseg));
          if (std::abs(a - s.varcs[k]) <= 1e-9) // a vertex: the segments either side of it
          {
            s.seg_lo.push_back(std::max(0, k - 1));
            s.seg_hi.push_back(std::min(k, nseg - 1));
          }
          else
          {
            s.seg_lo.push_back(std::min(k, nseg - 1));
            s.seg_hi.push_back(std::min(k, nseg - 1));
          }
        }
      return s;
    }

    // Exact check at the vertices. Two polylines that do not cross are closest at a vertex of one
    // of them, and that is also true of every place where they come closer than D: each such place
    // has its own closest approach, at a vertex or where they cross. Crossings are always found by
    // the sampling (the points there are about step / 2 apart). So comparing every vertex of each
    // path with the segments of the other finds every place the sampling can miss, because comparing
    // points overestimates distances. Such a place widens the zone next to it, or becomes a zone of
    // its own. The zone ends found by sampling stay as they are.
    inline void vertexGuard(const Sampled &A, const Sampled &B, int ia, int ib, double D, double step, std::vector<ConflictZone> &out, size_t first)
    {
      if (A.path.size() < 2 || B.path.size() < 2)
        return;
      if (A.lo.x() - D > B.hi.x() || B.lo.x() - D > A.hi.x() || A.lo.y() - D > B.hi.y() || B.lo.y() - D > A.hi.y())
        return;

      struct Hit
      {
        double a, b, d; // arc lengths on A and B, distance
      };
      std::vector<Hit> hits;
      std::vector<int> segs;
      // a point within D of a segment is within D + step / 2 of a sample on that segment, so two
      // cells of size D either way are enough
      auto scan = [&](const Sampled &V, const Sampled &S, bool v_is_a) {
        for (size_t k = 0; k < V.path.size(); ++k)
        {
          const Eigen::Vector2d &v = V.path[k];
          if (v.x() < S.lo.x() - D || v.x() > S.hi.x() + D || v.y() < S.lo.y() - D || v.y() > S.hi.y() + D)
            continue;
          const int cx = static_cast<int>(std::floor(v.x() / D)), cy = static_cast<int>(std::floor(v.y() / D));
          segs.clear();
          for (int dx = -2; dx <= 2; ++dx)
            for (int dy = -2; dy <= 2; ++dy)
            {
              auto it = S.cells.find(cellKey(cx + dx, cy + dy));
              if (it == S.cells.end())
                continue;
              for (int j : it->second)
              {
                segs.push_back(S.seg_lo[j]);
                segs.push_back(S.seg_hi[j]);
              }
            }
          std::sort(segs.begin(), segs.end());
          segs.erase(std::unique(segs.begin(), segs.end()), segs.end());
          double best = D, foot = 0.0;
          for (int s : segs)
          {
            double t;
            const double d = pointSegment(v, S.path[s], S.path[s + 1], t);
            if (d < best)
            {
              best = d;
              foot = S.varcs[s] + t * (S.varcs[s + 1] - S.varcs[s]);
            }
          }
          if (best < D)
            hits.push_back(v_is_a ? Hit{V.varcs[k], foot, best} : Hit{foot, V.varcs[k], best});
        }
      };
      scan(A, B, true);
      scan(B, A, false);

      for (const Hit &h : hits)
      {
        auto within = [&](const ConflictZone &z, double tol) {
          return h.a >= z.a_in - tol && h.a <= z.a_out + tol && h.b >= z.b_in - tol && h.b <= z.b_out + tol;
        };
        int pick = -1;
        for (size_t z = first; z < out.size() && pick < 0; ++z)
          if (within(out[z], step))
            pick = static_cast<int>(z);
        for (size_t z = first; z < out.size() && pick < 0; ++z)
          if (within(out[z], D))
            pick = static_cast<int>(z);
        if (pick < 0)
        {
          ConflictZone z;
          z.a = ia;
          z.b = ib;
          z.a_in = z.a_out = h.a;
          z.b_in = z.b_out = h.b;
          z.min_dist = h.d;
          out.push_back(z);
          pick = static_cast<int>(out.size()) - 1;
        }
        ConflictZone &z = out[pick];
        z.a_in = std::min(z.a_in, h.a);
        z.a_out = std::max(z.a_out, h.a);
        z.b_in = std::min(z.b_in, h.b);
        z.b_out = std::max(z.b_out, h.b);
        z.min_dist = std::min(z.min_dist, h.d);
        z.start_a = z.start_a || z.a_in <= 1e-9;
        z.goal_a = z.goal_a || z.a_out >= A.length - 1e-9;
        z.start_b = z.start_b || z.b_in <= 1e-9;
        z.goal_b = z.goal_b || z.b_out >= B.length - 1e-9;
      }
      std::sort(out.begin() + first, out.end(), [](const ConflictZone &x, const ConflictZone &y) { return x.a_in < y.a_in; });
    }

    struct Run
    {
      int i0, i1, j0, j1;
      double min_dist;
    };

    inline void zonesOfPair(const Sampled &A, const Sampled &B, int ia, int ib, double D, std::vector<ConflictZone> &out)
    {
      if (A.points.empty() || B.points.empty())
        return;
      if (A.lo.x() - D > B.hi.x() || B.lo.x() - D > A.hi.x() || A.lo.y() - D > B.hi.y() || B.lo.y() - D > A.hi.y())
        return;

      const int n = static_cast<int>(A.points.size());
      std::vector<int> nearest(n, -1), jlo(n, 0), jhi(n, 0);
      std::vector<double> dist(n, 0.0);
      for (int i = 0; i < n; ++i)
      {
        const Eigen::Vector2d &p = A.points[i];
        const int cx = static_cast<int>(std::floor(p.x() / D)), cy = static_cast<int>(std::floor(p.y() / D));
        double best = D;
        for (int dx = -1; dx <= 1; ++dx)
          for (int dy = -1; dy <= 1; ++dy)
          {
            auto it = B.cells.find(cellKey(cx + dx, cy + dy));
            if (it == B.cells.end())
              continue;
            for (int j : it->second)
            {
              double d = (B.points[j] - p).norm();
              if (d >= D)
                continue;
              if (nearest[i] < 0)
              {
                jlo[i] = jhi[i] = j;
                nearest[i] = j;
                best = d;
              }
              else
              {
                jlo[i] = std::min(jlo[i], j);
                jhi[i] = std::max(jhi[i], j);
                if (d < best)
                {
                  best = d;
                  nearest[i] = j;
                }
              }
            }
          }
        dist[i] = best;
      }

      // contiguous stretches on A, merged when they also touch on B: a robot weaving along the
      // edge of the other path is one zone, not many
      std::vector<Run> runs;
      for (int i = 0; i < n; ++i)
      {
        if (nearest[i] < 0)
          continue;
        const bool extend = !runs.empty() && runs.back().i1 == i - 1;
        if (!runs.empty() && !extend)
        {
          const Run &r = runs.back();
          double gap_a = A.arcs[i] - A.arcs[r.i1];
          double gap_b = 0.0;
          if (jlo[i] > r.j1)
            gap_b = B.arcs[jlo[i]] - B.arcs[r.j1];
          else if (jhi[i] < r.j0)
            gap_b = B.arcs[r.j0] - B.arcs[jhi[i]];
          if (gap_a >= D || gap_b >= D)
            runs.push_back({i, i, jlo[i], jhi[i], dist[i]});
          else
            runs.back().i1 = i;
        }
        else if (runs.empty())
        {
          runs.push_back({i, i, jlo[i], jhi[i], dist[i]});
        }
        else
        {
          runs.back().i1 = i;
        }
        Run &r = runs.back();
        r.j0 = std::min(r.j0, jlo[i]);
        r.j1 = std::max(r.j1, jhi[i]);
        r.min_dist = std::min(r.min_dist, dist[i]);
      }

      for (const Run &r : runs)
      {
        ConflictZone z;
        z.a = ia;
        z.b = ib;
        z.a_in = A.arcs[r.i0];
        z.a_out = A.arcs[r.i1];
        z.b_in = B.arcs[r.j0];
        z.b_out = B.arcs[r.j1];
        z.min_dist = r.min_dist;
        z.start_a = r.i0 == 0;
        z.goal_a = r.i1 == n - 1;
        z.start_b = r.j0 == 0;
        z.goal_b = r.j1 == static_cast<int>(B.points.size()) - 1;

        // Two straight paths crossing at an angle t stay within D of each other for 2 D / sin(t).
        // Only a zone longer than 5 D, so an angle under about 25 degrees, means they really run
        // alongside each other. There the correlation of the positions along both paths gives the direction.
        if (z.a_out - z.a_in >= 5.0 * D && z.b_out - z.b_in >= 5.0 * D)
        {
          double si = 0, sj = 0, sii = 0, sjj = 0, sij = 0;
          int m = 0;
          for (int i = r.i0; i <= r.i1; ++i)
          {
            if (nearest[i] < 0)
              continue;
            double x = A.arcs[i], y = B.arcs[nearest[i]];
            si += x;
            sj += y;
            sii += x * x;
            sjj += y * y;
            sij += x * y;
            ++m;
          }
          double cov = sij - si * sj / m;
          double var = std::sqrt(std::max(0.0, sii - si * si / m) * std::max(0.0, sjj - sj * sj / m));
          double corr = var > 1e-12 ? cov / var : 0.0;
          z.direction = corr > 0.5 ? 1 : (corr < -0.5 ? -1 : 0);
        }
        out.push_back(z);
      }
    }
  } // namespace detail

  // step: spacing of the points compared along each path; the vertices are always among them.
  // Comparing points finds the zones and their ends. It overestimates distances, by up to about
  // step^2 / (8 D) (2 mm with the defaults) now that the vertices are sampled (without them, a sharp
  // corner could be cut by step / 2), so it can miss a place where two paths come just under D apart;
  // vertexGuard then adds it, measured exactly.
  // A pair of paths has a zone exactly when the polylines come closer than D.
  inline std::vector<ConflictZone> findConflictZones(const std::vector<Path2> &paths, double D, double step = 0.1)
  {
    std::vector<detail::Sampled> sampled;
    sampled.reserve(paths.size());
    for (const auto &p : paths)
      sampled.push_back(detail::sample(p, D, step));

    std::vector<ConflictZone> zones;
    for (size_t a = 0; a < paths.size(); ++a)
      for (size_t b = a + 1; b < paths.size(); ++b)
      {
        const size_t first = zones.size();
        detail::zonesOfPair(sampled[a], sampled[b], static_cast<int>(a), static_cast<int>(b), D, zones);
        detail::vertexGuard(sampled[a], sampled[b], static_cast<int>(a), static_cast<int>(b), D, step, zones, first);
      }
    return zones;
  }

  inline ZoneStats summarizeZones(const std::vector<ConflictZone> &zones, const std::vector<Path2> &paths)
  {
    ZoneStats st;
    st.n_zones = static_cast<int>(zones.size());
    std::vector<std::vector<std::pair<double, double>>> covered(paths.size());
    std::vector<std::pair<int, int>> pairs;
    for (const auto &z : zones)
    {
      st.endpoint_zones += z.hasEndpoint();
      st.head_on_zones += z.direction < 0;
      st.same_dir_zones += z.direction > 0;
      st.zone_length += z.length();
      st.min_dist = std::min(st.min_dist, z.min_dist);
      pairs.emplace_back(z.a, z.b);
      covered[z.a].emplace_back(z.a_in, z.a_out);
      covered[z.b].emplace_back(z.b_in, z.b_out);
    }
    std::sort(pairs.begin(), pairs.end());
    st.conflict_pairs = static_cast<int>(std::unique(pairs.begin(), pairs.end()) - pairs.begin());

    double inside = 0.0, total = 0.0;
    for (size_t i = 0; i < paths.size(); ++i)
    {
      total += pathLength(paths[i]);
      auto &iv = covered[i];
      std::sort(iv.begin(), iv.end());
      double end = -1.0;
      for (const auto &p : iv)
      {
        double from = std::max(p.first, end);
        if (p.second > from)
        {
          inside += p.second - from;
          end = p.second;
        }
      }
    }
    st.overlap_fraction = total > 0.0 ? inside / total : 0.0;
    return st;
  }
} // namespace multi

#endif
