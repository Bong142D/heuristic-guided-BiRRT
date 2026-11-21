// Checks shortcut.h on maps given as functions. Exit code 0 = all passed.
#include "path_finder/multi/shortcut.h"
#include "path_finder/multi/path_utils.h"

#include <cstdio>
#include <random>

using Eigen::Vector3d;
using Path3 = std::vector<Vector3d>;

static int failures = 0;

#define CHECK(cond)                                       \
  do                                                      \
  {                                                       \
    if (!(cond))                                          \
    {                                                     \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond); \
      ++failures;                                         \
    }                                                     \
  } while (0)

// a wall x in [-1, 1], y < 5: the segment is sampled finely, like a ray over the grid
static bool freeOfWall(const Vector3d &p, const Vector3d &q)
{
  for (int i = 0; i <= 1000; ++i)
  {
    Vector3d s = p + (q - p) * (i / 1000.0);
    if (std::abs(s.x()) <= 1.0 && s.y() < 5.0)
      return false;
  }
  return true;
}

static double length(const Path3 &p)
{
  double l = 0;
  for (size_t i = 1; i < p.size(); ++i)
    l += (p[i] - p[i - 1]).norm();
  return l;
}

int main()
{
  { // zigzag on an empty map: one straight segment, same ends
    Path3 p;
    for (int i = 0; i <= 20; ++i)
      p.emplace_back(i, (i % 2) ? 1.0 : 0.0, 0.0);
    auto s = multi::shortcutPath(p, [](const Vector3d &, const Vector3d &) { return true; });
    CHECK(s.size() == 2);
    CHECK((s.front() - p.front()).norm() < 1e-12 && (s.back() - p.back()).norm() < 1e-12);
  }

  { // around the wall: every new segment is free, the path is shorter, the corner stays
    Path3 p;
    for (int i = 0; i <= 10; ++i)
      p.emplace_back(-5.0 + 0.3 * i, 0.5 * i, 0.0); // up the left side to (-2, 5)
    for (int i = 1; i <= 8; ++i)
      p.emplace_back(-2.0 + 0.5 * i, 5.0 + 0.5 * ((i % 2) ? 1 : 0), 0.0); // across, zigzag
    for (int i = 1; i <= 10; ++i)
      p.emplace_back(2.0 + 0.3 * i, 5.0 - 0.5 * i, 0.0); // down to (5, 0)
    for (size_t i = 1; i < p.size(); ++i)
      CHECK(freeOfWall(p[i - 1], p[i]));
    multi::ShortcutStats st;
    auto s = multi::shortcutPath(p, freeOfWall, 10, 10, &st);
    for (size_t i = 1; i < s.size(); ++i)
      CHECK(freeOfWall(s[i - 1], s[i]));
    CHECK(s.size() >= 3 && s.size() < p.size());
    CHECK(length(s) < length(p));
    CHECK((s.front() - p.front()).norm() < 1e-12 && (s.back() - p.back()).norm() < 1e-12);
    CHECK(st.checks > 0);
  }

  { // nothing to remove: a two-point path and a path that has to bend at every vertex
    Path3 two{Vector3d(0, 0, 0), Vector3d(1, 0, 0)};
    CHECK(multi::shortcutPath(two, freeOfWall).size() == 2);
    Path3 bend{Vector3d(-5, 0, 0), Vector3d(-1.5, 5.5, 0), Vector3d(1.5, 5.5, 0), Vector3d(5, 0, 0)};
    CHECK(multi::shortcutPath(bend, freeOfWall).size() == 4);
  }

  { // deterministic
    Path3 p;
    for (int i = 0; i <= 30; ++i)
      p.emplace_back(-6.0 + 0.4 * i, 6.0 + std::sin(i), 0.0);
    auto a = multi::shortcutPath(p, freeOfWall), b = multi::shortcutPath(p, freeOfWall);
    CHECK(a.size() == b.size());
    for (size_t i = 0; i < a.size() && i < b.size(); ++i)
      CHECK((a[i] - b[i]).norm() == 0.0);
  }

  { // segmentFreeXY against very dense sampling on random grids: it must never say "free" when a
    // sample falls in an occupied cell; it may say "blocked" where the segment only grazes a corner
    std::mt19937 gen(7);
    std::uniform_real_distribution<double> coord(-4.9, 4.9);
    const Eigen::Vector2d origin(-5.0, -5.0);
    const double res = 0.5;
    int disagree = 0, missed = 0, tested = 0;
    for (int g = 0; g < 50; ++g)
    {
      std::vector<char> occ(400);
      for (auto &c : occ)
        c = gen() % 6 == 0;
      auto cellFree = [&](int ix, int iy) { return ix >= 0 && iy >= 0 && ix < 20 && iy < 20 && !occ[ix * 20 + iy]; };
      for (int t = 0; t < 400; ++t)
      {
        Eigen::Vector2d a(coord(gen), coord(gen)), b(coord(gen), coord(gen));
        if (t % 4 == 0) // along a grid line, or diagonally through grid corners
        {
          a = Eigen::Vector2d(std::round(a.x()), std::round(a.y()));
          double bx = std::round(b.x());
          b = Eigen::Vector2d(bx, (t % 8) ? a.y() : a.y() + (bx - a.x()));
          if (std::abs(b.y()) > 4.9)
            continue;
        }
        bool fast = multi::segmentFreeXY(a, b, origin, res, cellFree);
        bool dense = true;
        for (int i = 0; i <= 20000 && dense; ++i)
        {
          Eigen::Vector2d c = (a + (b - a) * (i / 20000.0) - origin) / res;
          dense = cellFree((int)std::floor(c.x()), (int)std::floor(c.y()));
        }
        ++tested;
        missed += fast && !dense;   // unsafe: must never happen
        disagree += !fast && dense; // conservative at a corner or on a grid line: allowed
      }
    }
    CHECK(missed == 0);
    std::printf("segmentFreeXY: %d segments, %d unsafe, %d conservative\n", tested, missed, disagree);
  }

  if (failures == 0)
    std::printf("all shortcut tests passed\n");
  return failures == 0 ? 0 : 1;
}
