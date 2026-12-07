#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace wheeled_hybrid_nav {

struct Point3 { double x{0}, y{0}, z{0}; };
struct Ray { Point3 origin, endpoint; };
struct VisibilityFusionOptions {
  double tube_radius{.06}, endpoint_guard{.15}, hit_radius{.10};
  double max_range{6}, min_range{.35};
  int min_confirmations{3};
  double min_confirmation_span{.2}, confirmation_window{1}, clear_ttl{60}; // Zero retains until hit/reset.
};

class VisibilityFusion {
public:
  explicit VisibilityFusion(const VisibilityFusionOptions& options = {}) : options_(options) {
    const double values[]{options.tube_radius, options.endpoint_guard, options.hit_radius,
      options.max_range, options.min_range, options.min_confirmation_span,
      options.confirmation_window, options.clear_ttl};
    for (double value : values)
      if (!std::isfinite(value)) throw std::invalid_argument("non-finite visibility option");
    if (options.tube_radius <= 0 || options.endpoint_guard <= 0 || options.hit_radius <= 0 ||
        options.min_range < 0 || options.max_range <= options.min_range ||
        options.min_confirmations < 1 || options.min_confirmation_span < 0 ||
        options.confirmation_window <= 0 ||
        options.min_confirmation_span > options.confirmation_window || options.clear_ttl < 0)
      throw std::invalid_argument("invalid visibility option");
  }

  // An index/geometry change also requires the caller to rebuild its static map.
  bool setObstacles(const std::vector<Point3>& obstacles) {
    for (const auto& point : obstacles)
      if (!finite(point)) throw std::invalid_argument("non-finite static obstacle");
    if (obstacles.size() == points_.size() &&
        std::equal(obstacles.begin(), obstacles.end(), points_.begin(), samePoint)) return false;
    std::unordered_map<std::array<double, 3>, size_t, PointHash> old;
    old.reserve(points_.size());
    for (size_t i = 0; i < points_.size(); ++i) old.emplace(key(points_[i]), i);
    std::vector<Evidence> next(obstacles.size());
    for (size_t i = 0; i < obstacles.size(); ++i) {
      const auto found = old.find(key(obstacles[i]));
      if (found != old.end()) next[i] = evidence_[found->second];
    }
    points_ = obstacles;
    evidence_ = std::move(next);
    index_.build(points_);
    suppressed_count_ = 0;
    for (const auto& evidence : evidence_) suppressed_count_ += evidence.clear;
    return true;
  }

  bool observe(const std::vector<Ray>& rays, double source_stamp) {
    if (!std::isfinite(source_stamp) || source_stamp <= last_stamp_) return false;
    last_stamp_ = source_stamp;
    bool changed = expire(source_stamp);
    std::vector<Ray> valid;
    std::vector<Point3> endpoints;
    valid.reserve(rays.size());
    endpoints.reserve(rays.size());
    for (const auto& ray : rays) {
      if (!finite(ray.origin) || !finite(ray.endpoint)) continue;
      const double length = std::sqrt(distanceSquared(ray.origin, ray.endpoint));
      if (!std::isfinite(length) || length <= 0) continue;
      valid.push_back(ray);
      endpoints.push_back(ray.endpoint);
    }
    Index endpoint_index;
    endpoint_index.build(endpoints);
    std::vector<unsigned char> free(points_.size(), 0), hit(points_.size(), 0);
    std::vector<size_t> candidates;
    const double tube2 = options_.tube_radius * options_.tube_radius;
    const double hit2 = options_.hit_radius * options_.hit_radius;
    for (const auto& ray : valid) {
      const double length = std::sqrt(distanceSquared(ray.origin, ray.endpoint));
      const Point3 direction{(ray.endpoint.x-ray.origin.x)/length,
        (ray.endpoint.y-ray.origin.y)/length, (ray.endpoint.z-ray.origin.z)/length};
      index_.query(points_, ray.endpoint, {1, 0, 0}, 0, 0, options_.hit_radius,
        [&](size_t i) { if (distanceSquared(points_[i], ray.endpoint) <= hit2) hit[i] = 1; });
      double end = std::min(length - options_.endpoint_guard, options_.max_range);
      if (end <= options_.min_range) continue;
      candidates.clear();
      index_.query(points_, ray.origin, direction, options_.min_range, end,
        options_.tube_radius, [&](size_t i) {
          if (free[i] || hit[i]) return;
          const double along = projection(points_[i], ray.origin, direction);
          if (along >= options_.min_range && along < end &&
              radialSquared(points_[i], ray.origin, direction, along) <= tube2) candidates.push_back(i);
        });
      if (candidates.empty()) continue;
      // A farther return cannot see through a nearer return from this scan.
      double nearest_return = end + options_.endpoint_guard;
      endpoint_index.query(endpoints, ray.origin, direction, 0,
        nearest_return, options_.tube_radius, [&](size_t i) {
          const double along = projection(endpoints[i], ray.origin, direction);
          if (along > 0 && radialSquared(endpoints[i], ray.origin, direction, along) <= tube2)
            nearest_return = std::min(nearest_return, along);
        });
      end = nearest_return - options_.endpoint_guard;
      if (end <= options_.min_range) continue;
      for (size_t i : candidates)
        if (projection(points_[i], ray.origin, direction) < end) free[i] = 1;
    }
    for (size_t i = 0; i < evidence_.size(); ++i) {
      auto& evidence = evidence_[i];
      if (hit[i]) {
        if (evidence.clear) { --suppressed_count_; changed = true; }
        evidence = Evidence{};
      } else if (free[i]) {
        if (evidence.clear) {
          evidence.last_free = source_stamp;
          continue;
        }
        auto& votes = evidence.votes;
        votes.erase(votes.begin(), std::lower_bound(votes.begin(), votes.end(),
          source_stamp - options_.confirmation_window));
        votes.push_back(source_stamp);
        if (votes.size() >= static_cast<size_t>(options_.min_confirmations) &&
            source_stamp - votes.front() + 1e-9 >= options_.min_confirmation_span) {
          evidence.clear = true;
          evidence.last_free = source_stamp;
          votes.clear();
          ++suppressed_count_;
          changed = true;
        }
      }
    }
    return changed;
  }

  bool expire(double now) {
    if (!std::isfinite(now) || options_.clear_ttl == 0.) return false;
    bool changed = false;
    for (auto& evidence : evidence_) {
      if (evidence.clear && now - evidence.last_free >= options_.clear_ttl) {
        evidence = Evidence{};
        --suppressed_count_;
        changed = true;
      }
    }
    return changed;
  }

  bool suppressed(size_t index) const { return evidence_.at(index).clear; }
  size_t suppressedCount() const { return suppressed_count_; }
  size_t size() const { return points_.size(); }
  void reset() {
    evidence_.assign(points_.size(), Evidence{});
    suppressed_count_ = 0;
    last_stamp_ = -std::numeric_limits<double>::infinity();
  }

private:
  static bool finite(const Point3& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
  }
  static bool samePoint(const Point3& a, const Point3& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
  }
  static std::array<double, 3> key(const Point3& p) { return {{p.x, p.y, p.z}}; }
  struct PointHash {
    size_t operator()(const std::array<double, 3>& p) const {
      size_t result = 0;
      for (double value : p) result ^= std::hash<double>{}(value) +
        0x9e3779b9 + (result << 6) + (result >> 2);
      return result;
    }
  };
  static double coordinate(const Point3& p, int axis) {
    return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
  }
  static double distanceSquared(const Point3& a, const Point3& b) {
    const double x=a.x-b.x, y=a.y-b.y, z=a.z-b.z;
    return x*x+y*y+z*z;
  }
  static double projection(const Point3& p, const Point3& origin, const Point3& direction) {
    return (p.x-origin.x)*direction.x + (p.y-origin.y)*direction.y +
      (p.z-origin.z)*direction.z;
  }
  static double radialSquared(const Point3& p, const Point3& origin,
      const Point3& direction, double along) {
    const double x=p.x-origin.x-along*direction.x;
    const double y=p.y-origin.y-along*direction.y;
    const double z=p.z-origin.z-along*direction.z;
    return x*x+y*y+z*z;
  }

  // Both indexes query only points near a ray, avoiding static_points * returns work.
  struct Index {
    struct Node {
      Point3 low, high;
      size_t begin{0}, end{0};
      int left{-1}, right{-1};
    };
    std::vector<size_t> order;
    std::vector<Node> nodes;
    void build(const std::vector<Point3>& points) {
      order.resize(points.size());
      std::iota(order.begin(), order.end(), 0);
      nodes.clear();
      nodes.reserve(points.size()*2);
      if (!points.empty()) buildNode(points, 0, points.size());
    }
    int buildNode(const std::vector<Point3>& points, size_t begin, size_t end) {
      const int index = static_cast<int>(nodes.size());
      Node node;
      node.begin=begin; node.end=end; node.low=node.high=points[order[begin]];
      for (size_t i=begin+1; i<end; ++i) {
        const auto& p=points[order[i]];
        node.low.x=std::min(node.low.x,p.x); node.high.x=std::max(node.high.x,p.x);
        node.low.y=std::min(node.low.y,p.y); node.high.y=std::max(node.high.y,p.y);
        node.low.z=std::min(node.low.z,p.z); node.high.z=std::max(node.high.z,p.z);
      }
      nodes.push_back(node);
      if (end-begin > 8) {
        int axis=0;
        if (node.high.y-node.low.y > node.high.x-node.low.x) axis=1;
        if (node.high.z-node.low.z > coordinate(node.high,axis)-coordinate(node.low,axis)) axis=2;
        const size_t middle=begin+(end-begin)/2;
        std::nth_element(order.begin()+begin,order.begin()+middle,order.begin()+end,
          [&](size_t a,size_t b) { return coordinate(points[a],axis)<coordinate(points[b],axis); });
        const int left=buildNode(points,begin,middle), right=buildNode(points,middle,end);
        nodes[index].left=left; nodes[index].right=right;
      }
      return index;
    }
    static bool intersects(const Node& node, const Point3& origin, const Point3& direction,
        double begin, double end, double radius) {
      for (int axis=0; axis<3; ++axis) {
        const double low=coordinate(node.low,axis)-radius;
        const double high=coordinate(node.high,axis)+radius;
        const double start=coordinate(origin,axis), delta=coordinate(direction,axis);
        if (std::abs(delta) < 1e-15) {
          if (start < low || start > high) return false;
        } else {
          double a=(low-start)/delta, b=(high-start)/delta;
          if (a>b) std::swap(a,b);
          begin=std::max(begin,a); end=std::min(end,b);
          if (begin>end) return false;
        }
      }
      return true;
    }
    template<typename Callback>
    void query(const std::vector<Point3>& points, const Point3& origin,
        const Point3& direction, double begin, const double& end, double radius, Callback callback) const {
      if (!nodes.empty()) queryNode(0,points,origin,direction,begin,end,radius,callback);
    }
    template<typename Callback>
    void queryNode(int index, const std::vector<Point3>& points, const Point3& origin,
        const Point3& direction, double begin, const double& end, double radius, Callback& callback) const {
      const auto& node=nodes[index];
      if (!intersects(node,origin,direction,begin,end,radius)) return;
      if (node.left < 0) {
        for (size_t i=node.begin; i<node.end; ++i) callback(order[i]);
      } else {
        queryNode(node.left,points,origin,direction,begin,end,radius,callback);
        queryNode(node.right,points,origin,direction,begin,end,radius,callback);
      }
    }
  };
  struct Evidence { std::vector<double> votes; double last_free{0}; bool clear{false}; };
  VisibilityFusionOptions options_;
  std::vector<Point3> points_;
  std::vector<Evidence> evidence_;
  Index index_;
  size_t suppressed_count_{0};
  double last_stamp_{-std::numeric_limits<double>::infinity()};
};

}  // namespace wheeled_hybrid_nav
