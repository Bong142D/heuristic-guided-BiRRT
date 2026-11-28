// I1: the paths of the robots planned earlier, as a "soft obstacle" for the robot being planned.
// A grid over the XY plane keeps, for every cell near an earlier path, the segment of those paths
// nearest to the cell centre; a query measures the exact distance to that segment. From it come a weight (1 where the robot would conflict with an earlier path, falling to 0
// at `radius`) and the direction away from the nearest earlier path.
// Nothing here is an obstacle: the planner may still go through, it only prefers not to.
#ifndef MULTI_SOFT_FIELD_H
#define MULTI_SOFT_FIELD_H

#include <Eigen/Eigen>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace multi
{
  class SoftField
  {
  public:
    // origin, size: the XY area of the map. D: conflict distance. radius: where the weight reaches
    // 0; radius <= D gives a weight of 1 inside D and 0 outside.
    SoftField(const Eigen::Vector2d &origin, const Eigen::Vector2d &size, double res, double D, double radius)
        : origin_(origin), res_(res), D_(D), R_(std::max(radius, D))
    {
      nx_ = std::max(1, (int)std::ceil(size.x() / res));
      ny_ = std::max(1, (int)std::ceil(size.y() / res));
      dist_.assign((size_t)nx_ * ny_, inf());
      seg_.assign((size_t)nx_ * ny_, std::array<float, 4>{});
    }

    void clear()
    {
      if (empty_)
        return;
      std::fill(dist_.begin(), dist_.end(), inf());
      empty_ = true;
    }

    bool empty() const { return empty_; }
    double D() const { return D_; }
    double radius() const { return R_; }
    double resolution() const { return res_; }

    // Adds a path (a polyline; a single point is a disc). Cells whose centre lies within
    // radius + one cell diagonal of it learn their nearest segment, so that every point within
    // `radius` of the path finds the path in its own cell.
    template <typename Point>
    void addPath(const std::vector<Point> &path)
    {
      if (path.empty())
        return;
      empty_ = false;
      const double band = R_ + res_ * std::sqrt(2.0);
      for (size_t k = 0; k < path.size(); ++k)
      {
        const Eigen::Vector2d a(path[k].x(), path[k].y());
        const size_t k1 = k + 1 < path.size() ? k + 1 : k;
        const Eigen::Vector2d b(path[k1].x(), path[k1].y());
        if (k1 == k && k > 0)
          break; // the last vertex was the end of the previous segment
        const int x0 = std::max(0, cell(std::min(a.x(), b.x()) - band, origin_.x()));
        const int x1 = std::min(nx_ - 1, cell(std::max(a.x(), b.x()) + band, origin_.x()));
        const int y0 = std::max(0, cell(std::min(a.y(), b.y()) - band, origin_.y()));
        const int y1 = std::min(ny_ - 1, cell(std::max(a.y(), b.y()) + band, origin_.y()));
        for (int x = x0; x <= x1; ++x)
          for (int y = y0; y <= y1; ++y)
          {
            const Eigen::Vector2d c(origin_.x() + (x + 0.5) * res_, origin_.y() + (y + 0.5) * res_);
            const Eigen::Vector2d q = closestOnSegment(a, b, c);
            const double d = (c - q).norm();
            const size_t i = (size_t)x * ny_ + y;
            if (d < band && d < dist_[i])
            {
              dist_[i] = (float)d;
              seg_[i] = {(float)a.x(), (float)a.y(), (float)b.x(), (float)b.y()};
            }
          }
      }
    }

    // Distance from p to the segment its cell knows of; +inf when no earlier path is near. Never
    // below the true distance to the earlier paths, and equal to it unless p and its cell centre
    // have different nearest segments.
    double distance(double px, double py) const
    {
      const size_t i = index(px, py);
      if (i == npos() || !(dist_[i] < inf()))
        return inf();
      const Eigen::Vector2d p(px, py);
      return (p - nearest(i, p)).norm();
    }

    double weight(double px, double py) const { return weightAt(distance(px, py)); }

    double weightAt(double d) const
    {
      if (d < D_)
        return 1.0;
      if (d >= R_)
        return 0.0;
      return (R_ - d) / (R_ - D_);
    }

    // Unit XY vector from the nearest earlier path towards p; zero when none is near or p is on it.
    Eigen::Vector2d away(double px, double py) const
    {
      const size_t i = index(px, py);
      if (i == npos() || !(dist_[i] < inf()))
        return Eigen::Vector2d::Zero();
      const Eigen::Vector2d p(px, py);
      const Eigen::Vector2d v = p - nearest(i, p);
      const double n = v.norm();
      return n > 1e-9 ? Eigen::Vector2d(v / n) : Eigen::Vector2d::Zero();
    }

    // Length of the segment a-b where each metre counts 1 + cost * weight, by the midpoint rule
    // on steps of half a cell.
    double weightedLength(const Eigen::Vector2d &a, const Eigen::Vector2d &b, double cost) const
    {
      const double len = (b - a).norm();
      if (cost <= 0.0 || empty_ || len <= 0.0)
        return len;
      const int n = std::max(1, (int)std::ceil(len / (0.5 * res_)));
      double sum = 0.0;
      for (int i = 0; i < n; ++i)
      {
        const Eigen::Vector2d p = a + (b - a) * ((i + 0.5) / n);
        sum += weight(p.x(), p.y());
      }
      return len * (1.0 + cost * sum / n);
    }

    static Eigen::Vector2d closestOnSegment(const Eigen::Vector2d &a, const Eigen::Vector2d &b, const Eigen::Vector2d &p)
    {
      const Eigen::Vector2d ab = b - a;
      const double l2 = ab.squaredNorm();
      if (l2 <= 0.0)
        return a;
      const double t = std::min(1.0, std::max(0.0, (p - a).dot(ab) / l2));
      return a + t * ab;
    }

  private:
    Eigen::Vector2d origin_;
    double res_, D_, R_;
    int nx_ = 0, ny_ = 0;
    bool empty_ = true;
    std::vector<float> dist_;
    std::vector<std::array<float, 4>> seg_; // nearest segment of each cell: a.x, a.y, b.x, b.y

    static float inf() { return std::numeric_limits<float>::infinity(); }
    static size_t npos() { return std::numeric_limits<size_t>::max(); }
    int cell(double v, double o) const { return (int)std::floor((v - o) / res_); }
    Eigen::Vector2d nearest(size_t i, const Eigen::Vector2d &p) const
    {
      const float *s = seg_[i].data();
      return closestOnSegment(Eigen::Vector2d(s[0], s[1]), Eigen::Vector2d(s[2], s[3]), p);
    }
    size_t index(double px, double py) const
    {
      const int x = cell(px, origin_.x()), y = cell(py, origin_.y());
      if (x < 0 || x >= nx_ || y < 0 || y >= ny_)
        return npos();
      return (size_t)x * ny_ + y;
    }
  };
} // namespace multi

#endif
