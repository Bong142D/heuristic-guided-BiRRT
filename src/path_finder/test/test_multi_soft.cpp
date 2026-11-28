// Checks soft_field.h (I1) against exact point-to-polyline distances. Exit code 0 = all passed.
#include "path_finder/multi/soft_field.h"
#include "path_finder/multi/shortcut.h"

#include <cstdio>
#include <random>

using Eigen::Vector2d;
using Eigen::Vector3d;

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

static double polylineDist(const std::vector<std::vector<Vector3d>> &paths, const Vector2d &p)
{
  double best = std::numeric_limits<double>::infinity();
  for (const auto &path : paths)
    for (size_t k = 0; k < path.size(); ++k)
    {
      const Vector2d a = path[k].head<2>(), b = path[k + 1 < path.size() ? k + 1 : k].head<2>();
      best = std::min(best, (p - multi::SoftField::closestOnSegment(a, b, p)).norm());
    }
  return best;
}

int main()
{
  const double D = 0.6, R = 1.2, res = 0.25;
  multi::SoftField f(Vector2d(-10, -10), Vector2d(20, 20), res, D, R);
  CHECK(f.empty());
  CHECK(f.weight(0, 0) == 0.0);
  CHECK(f.away(0, 0).norm() == 0.0);

  { // weight profile across a straight path along x
    f.addPath(std::vector<Vector3d>{{-5, 0, 0}, {5, 0, 0}});
    CHECK(!f.empty());
    CHECK(f.weight(0.0, 0.0) == 1.0);
    CHECK(f.weight(0.3, 0.59) == 1.0);
    CHECK(std::abs(f.weight(0.3, 0.9) - 0.5) < 1e-6);
    CHECK(f.weight(0.3, 1.21) == 0.0);
    CHECK(f.weight(0.3, -3.0) == 0.0);
    CHECK((f.away(1.1, 0.4) - Vector2d(0, 1)).norm() < 1e-6);
    CHECK((f.away(1.1, -0.4) - Vector2d(0, -1)).norm() < 1e-6);
    // past the end the nearest point is the end vertex
    CHECK((f.away(5.5, 0.0) - Vector2d(1, 0)).norm() < 1e-6);
    // weighted length: 2 m fully inside D, cost 3 -> 2 * (1 + 3)
    CHECK(std::abs(f.weightedLength(Vector2d(-1, 0.1), Vector2d(1, 0.1), 3.0) - 8.0) < 1e-6);
    CHECK(std::abs(f.weightedLength(Vector2d(-1, 5), Vector2d(1, 5), 3.0) - 2.0) < 1e-12);
    CHECK(std::abs(f.weightedLength(Vector2d(-1, 0.1), Vector2d(1, 0.1), 0.0) - 2.0) < 1e-12);
    f.clear();
    CHECK(f.empty());
    CHECK(f.weight(0.0, 0.0) == 0.0);
  }

  { // random polylines: the field distance matches the exact one wherever it matters (< R)
    std::mt19937 gen(3);
    std::uniform_real_distribution<double> u(-9.0, 9.0);
    std::vector<std::vector<Vector3d>> paths;
    for (int k = 0; k < 3; ++k)
    {
      std::vector<Vector3d> p;
      for (int i = 0; i < 6; ++i)
        p.emplace_back(u(gen), u(gen), 0.0);
      paths.push_back(p);
      f.addPath(p);
    }
    paths.push_back({Vector3d(2.0, -3.0, 0.0)}); // a single point is a disc
    f.addPath(paths.back());
    int checked = 0, bad = 0;
    double worst = 0.0;
    for (int i = 0; i < 20000; ++i)
    {
      const Vector2d p(u(gen), u(gen));
      const double exact = polylineDist(paths, p), field = f.distance(p.x(), p.y());
      if (exact < R)
      {
        ++checked;
        // the cell keeps the segment nearest its centre (as floats): never closer than the truth
        const double err = field - exact;
        worst = std::max(worst, err);
        if (!(err > -1e-4 && err <= res * std::sqrt(2.0) + 1e-4))
          ++bad;
        // the weight may only err towards the earlier paths being farther away
        if (f.weight(p.x(), p.y()) > f.weightAt(exact) + 1e-4)
          ++bad;
      }
      else if (field < exact - 1e-6)
        ++bad;
    }
    std::printf("random: %d points within R, worst excess %.3f m\n", checked, worst);
    CHECK(checked > 1000);
    CHECK(bad == 0);
  }

  { // indexed shortcut that refuses to cost more near the field keeps a detour around a path
    multi::SoftField g(Vector2d(-10, -10), Vector2d(20, 20), res, D, R);
    g.addPath(std::vector<Vector3d>{{0, -5, 0}, {0, 5, 0}}); // an earlier path along y
    // a path that crosses the earlier path square-on, then a tempting diagonal shortcut along it
    std::vector<Vector3d> p{{-3, -4, 0}, {-0.5, -4, 0}, {0.5, -4, 0}, {0.5, 4, 0}};
    auto wl = [&](const Vector3d &a, const Vector3d &b) { return g.weightedLength(a.head<2>(), b.head<2>(), 5.0); };
    auto s = multi::shortcutPathIndexed(p, [&](const std::vector<Vector3d> &cur, int i, int k) {
      double sub = 0.0;
      for (int j = i; j < k; ++j)
        sub += wl(cur[j], cur[j + 1]);
      return wl(cur[i], cur[k]) <= sub + 1e-9;
    });
    double before = 0.0, after = 0.0;
    for (size_t i = 1; i < p.size(); ++i)
      before += wl(p[i - 1], p[i]);
    for (size_t i = 1; i < s.size(); ++i)
      after += wl(s[i - 1], s[i]);
    CHECK(after <= before + 1e-9);
    CHECK((s.front() - p.front()).norm() < 1e-12 && (s.back() - p.back()).norm() < 1e-12);
    // the plain shortcut on the same path takes the straight line
    auto plain = multi::shortcutPath(p, [](const Vector3d &, const Vector3d &) { return true; });
    CHECK(plain.size() == 2);
  }

  if (failures == 0)
    std::printf("test_multi_soft: all passed\n");
  return failures == 0 ? 0 : 1;
}
