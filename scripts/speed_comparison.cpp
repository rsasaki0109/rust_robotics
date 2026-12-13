// Speed comparison benchmark: C++ ports of the Rust implementations.
//
// Each benchmark mirrors the algorithm and data structures used by the Rust
// crate (and by PythonRobotics / CppRobotics) so the numbers compare language
// and toolchain, not algorithm choice:
//
//   a_star       crates/rust_robotics_planning/src/a_star.rs (+ grid.rs)
//                binary heap open set + hash map closed set, 8-connected,
//                no corner cutting, 100x100 grid with internal wall
//   rrt          crates/rust_robotics_planning/src/rrt.rs
//                same scenario/config, polyline-vs-circle collision check
//   ekf          crates/rust_robotics_localization/src/ekf.rs
//                4-state EKF with Eigen fixed-size matrices (like nalgebra)
//   cubic_spline crates/rust_robotics_planning/src/cubic_spline_planner.rs
//                dense matrix inverse for the tridiagonal system (like the
//                Rust/Python versions), sampled every 0.1 m
//
// Outputs CSV to stdout: algorithm,cpp_ms,runs  (same format as the Rust
// example `speed_comparison` and scripts/speed_comparison.py)
//
// Options (shared with the Rust and Python versions):
//   --only <algo>  run a single benchmark (a_star, rrt, ekf, cubic_spline)
//   --results      print computed results (algorithm,metric,value) instead of
//                  timings, for cross-language agreement checks
//
// Build and run (requires Eigen 3):
//   g++ -std=c++17 -O3 -DNDEBUG -I/usr/include/eigen3 scripts/speed_comparison.cpp -o /tmp/speed_comparison_cpp
//   /tmp/speed_comparison_cpp > /tmp/cpp_bench.csv
//
// or simply: ./scripts/run_speed_comparison.sh

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <queue>
#include <random>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

double elapsed_ms(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Keep results observable so the optimizer cannot drop the work.
volatile double g_sink = 0.0;

// ---------------------------------------------------------------------------
// A*
// ---------------------------------------------------------------------------

struct GridMap {
    double resolution;
    double min_x, min_y, max_x, max_y;
    int x_width, y_width;
    std::vector<std::vector<unsigned char>> obstacle_map;  // like Vec<Vec<bool>>

    GridMap(const std::vector<double>& ox, const std::vector<double>& oy, double res,
            double robot_radius)
        : resolution(res) {
        min_x = std::round(*std::min_element(ox.begin(), ox.end()));
        min_y = std::round(*std::min_element(oy.begin(), oy.end()));
        max_x = std::round(*std::max_element(ox.begin(), ox.end()));
        max_y = std::round(*std::max_element(oy.begin(), oy.end()));
        x_width = static_cast<int>(std::round((max_x - min_x) / resolution));
        y_width = static_cast<int>(std::round((max_y - min_y) / resolution));
        obstacle_map.assign(x_width, std::vector<unsigned char>(y_width, 0));

        const int reach = static_cast<int>(std::ceil(robot_radius / resolution)) + 1;
        for (size_t k = 0; k < ox.size(); ++k) {
            const double iox = ox[k], ioy = oy[k];
            const int cx = static_cast<int>(std::round((iox - min_x) / resolution));
            const int cy = static_cast<int>(std::round((ioy - min_y) / resolution));
            for (int ix = std::max(cx - reach, 0); ix <= std::min(cx + reach, x_width - 1); ++ix) {
                const double x = ix * resolution + min_x;
                for (int iy = std::max(cy - reach, 0); iy <= std::min(cy + reach, y_width - 1);
                     ++iy) {
                    if (obstacle_map[ix][iy]) continue;
                    const double y = iy * resolution + min_y;
                    if (std::hypot(iox - x, ioy - y) <= robot_radius) obstacle_map[ix][iy] = 1;
                }
            }
        }
    }

    int x_index(double x) const { return static_cast<int>(std::round((x - min_x) / resolution)); }
    int y_index(double y) const { return static_cast<int>(std::round((y - min_y) / resolution)); }
    double x_pos(int ix) const { return ix * resolution + min_x; }
    double y_pos(int iy) const { return iy * resolution + min_y; }
    int index(int x, int y) const {
        return (y - static_cast<int>(min_y)) * x_width + (x - static_cast<int>(min_x));
    }

    bool is_valid(int x, int y) const {
        const double px = x_pos(x), py = y_pos(y);
        if (px < min_x || py < min_y || px >= max_x || py >= max_y) return false;
        if (x < 0 || x >= x_width || y < 0 || y >= y_width) return false;
        return !obstacle_map[x][y];
    }

    bool is_valid_offset(int x, int y, int dx, int dy) const {
        if (!is_valid(x, y) || !is_valid(x + dx, y + dy)) return false;
        if (dx != 0 && dy != 0) return is_valid(x + dx, y) && is_valid(x, y + dy);
        return true;
    }
};

struct AStarNode {
    int x, y;
    double cost;
    long parent;  // -1 = none
};

struct PriorityNode {
    int x, y;
    double cost, priority;
    size_t index;
    bool operator<(const PriorityNode& o) const { return priority > o.priority; }  // min-heap
};

struct Motion {
    int dx, dy;
    double cost;
};

class AStarPlanner {
public:
    AStarPlanner(const std::vector<double>& ox, const std::vector<double>& oy, double res,
                 double rr)
        : grid_(ox, oy, res, rr),
          motion_{{1, 0, 1.0},           {0, 1, 1.0},          {-1, 0, 1.0},
                  {0, -1, 1.0},          {-1, -1, M_SQRT2},    {-1, 1, M_SQRT2},
                  {1, -1, M_SQRT2},      {1, 1, M_SQRT2}} {}

    std::optional<std::pair<std::vector<double>, std::vector<double>>> planning(
        double sx, double sy, double gx, double gy) const {
        const int start_x = grid_.x_index(sx), start_y = grid_.y_index(sy);
        const int goal_x = grid_.x_index(gx), goal_y = grid_.y_index(gy);
        if (!grid_.is_valid(start_x, start_y) || !grid_.is_valid(goal_x, goal_y)) {
            return std::nullopt;
        }

        std::priority_queue<PriorityNode> open_set;
        std::unordered_map<int, size_t> closed_set;
        std::vector<AStarNode> nodes;

        nodes.push_back({start_x, start_y, 0.0, -1});
        open_set.push({start_x, start_y, 0.0, heuristic(start_x, start_y, goal_x, goal_y), 0});

        while (!open_set.empty()) {
            const PriorityNode current = open_set.top();
            open_set.pop();
            const int cur_index = grid_.index(current.x, current.y);
            if (closed_set.count(cur_index)) continue;

            if (current.x == goal_x && current.y == goal_y) {
                std::vector<double> rx, ry;
                long i = static_cast<long>(current.index);
                while (i >= 0) {
                    rx.push_back(grid_.x_pos(nodes[i].x));
                    ry.push_back(grid_.y_pos(nodes[i].y));
                    i = nodes[i].parent;
                }
                std::reverse(rx.begin(), rx.end());
                std::reverse(ry.begin(), ry.end());
                return std::make_pair(std::move(rx), std::move(ry));
            }

            closed_set.emplace(cur_index, current.index);

            for (const Motion& m : motion_) {
                const int nx = current.x + m.dx, ny = current.y + m.dy;
                const double new_cost = current.cost + m.cost;
                const int n_index = grid_.index(nx, ny);
                if (!grid_.is_valid_offset(current.x, current.y, m.dx, m.dy)) continue;
                if (closed_set.count(n_index)) continue;
                nodes.push_back({nx, ny, new_cost, static_cast<long>(current.index)});
                open_set.push({nx, ny, new_cost, new_cost + heuristic(nx, ny, goal_x, goal_y),
                               nodes.size() - 1});
            }
        }
        return std::nullopt;
    }

private:
    static double heuristic(int x1, int y1, int x2, int y2) {
        return std::sqrt(static_cast<double>((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2)));
    }

    GridMap grid_;
    std::vector<Motion> motion_;
};

void create_grid_obstacles(std::vector<double>& ox, std::vector<double>& oy) {
    for (int i = 0; i <= 100; ++i) {
        ox.push_back(i); oy.push_back(0.0);
        ox.push_back(i); oy.push_back(100.0);
        ox.push_back(0.0); oy.push_back(i);
        ox.push_back(100.0); oy.push_back(i);
    }
    for (int i = 20; i < 80; ++i) {
        ox.push_back(50.0); oy.push_back(i);
    }
}

double bench_a_star(int runs) {
    std::vector<double> ox, oy;
    create_grid_obstacles(ox, oy);
    const AStarPlanner planner(ox, oy, 1.0, 0.5);

    auto first = planner.planning(10.0, 10.0, 90.0, 90.0);
    std::fprintf(stderr, "  [check] A* path points: %zu\n", first ? first->first.size() : 0);

    const auto start = Clock::now();
    for (int i = 0; i < runs; ++i) {
        auto path = planner.planning(10.0, 10.0, 90.0, 90.0);
        g_sink = g_sink + (path ? path->first.size() : 0);
    }
    return elapsed_ms(start) / runs;
}

// ---------------------------------------------------------------------------
// RRT
// ---------------------------------------------------------------------------

struct RRTNode {
    double x, y;
    std::vector<double> path_x, path_y;
    long parent = -1;
    RRTNode(double x_, double y_) : x(x_), y(y_) {}
};

struct CircleObstacle {
    double x, y, radius;
};

struct RRTConfig {
    double expand_dis = 3.0;
    double path_resolution = 0.5;
    int goal_sample_rate = 5;
    int max_iter = 500;
    double robot_radius = 0.8;
};

bool polyline_within(const std::vector<double>& xs, const std::vector<double>& ys, double px,
                     double py, double reach) {
    auto dist2 = [&](double ax, double ay, double bx, double by) {
        const double dx = bx - ax, dy = by - ay;
        const double l2 = dx * dx + dy * dy;
        const double t =
            l2 > 0.0 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0.0, 1.0) : 0.0;
        const double cx = ax + t * dx - px, cy = ay + t * dy - py;
        return cx * cx + cy * cy;
    };
    const double reach2 = reach * reach;
    const size_t n = std::min(xs.size(), ys.size());
    if (n == 0) return false;
    if (n == 1) return dist2(xs[0], ys[0], xs[0], ys[0]) <= reach2;
    for (size_t i = 0; i + 1 < n; ++i) {
        if (dist2(xs[i], ys[i], xs[i + 1], ys[i + 1]) <= reach2) return true;
    }
    return false;
}

class RRTPlanner {
public:
    RRTPlanner(std::vector<CircleObstacle> obstacles, double xmin, double xmax, double ymin,
               double ymax, RRTConfig config, std::mt19937_64& rng)
        : config_(config),
          obstacles_(std::move(obstacles)),
          xmin_(xmin), xmax_(xmax), ymin_(ymin), ymax_(ymax),
          goal_(0.0, 0.0),
          rng_(rng) {}

    std::optional<std::vector<std::pair<double, double>>> planning(double sx, double sy,
                                                                   double gx, double gy) {
        node_list_.clear();
        node_list_.emplace_back(sx, sy);
        goal_ = RRTNode(gx, gy);
        for (int it = 0; it < config_.max_iter; ++it) {
            const RRTNode rnd = random_node();
            const size_t nearest_ind = nearest_index(rnd);
            const RRTNode nearest = node_list_[nearest_ind];  // clone, like the Rust port
            RRTNode new_node = steer(nearest, rnd, config_.expand_dis);
            if (check_collision(new_node)) {
                new_node.parent = static_cast<long>(nearest_ind);
                node_list_.push_back(std::move(new_node));
                const RRTNode& last = node_list_.back();
                if (std::hypot(last.x - goal_.x, last.y - goal_.y) <= config_.expand_dis) {
                    const RRTNode final_node = steer(last, goal_, config_.expand_dis);
                    if (check_collision(final_node)) return final_course(node_list_.size() - 1);
                }
            }
        }
        return std::nullopt;
    }

private:
    RRTNode random_node() {
        std::uniform_int_distribution<int> pct(0, 100);
        if (pct(rng_) > config_.goal_sample_rate) {
            std::uniform_real_distribution<double> ux(xmin_, xmax_), uy(ymin_, ymax_);
            const double x = ux(rng_);
            return RRTNode(x, uy(rng_));
        }
        return RRTNode(goal_.x, goal_.y);
    }

    size_t nearest_index(const RRTNode& rnd) const {
        double min_dist = INFINITY;
        size_t min_ind = 0;
        for (size_t i = 0; i < node_list_.size(); ++i) {
            const double dx = node_list_[i].x - rnd.x, dy = node_list_[i].y - rnd.y;
            const double d = dx * dx + dy * dy;
            if (d < min_dist) {
                min_dist = d;
                min_ind = i;
            }
        }
        return min_ind;
    }

    RRTNode steer(const RRTNode& from, const RRTNode& to, double extend_length) const {
        RRTNode node(from.x, from.y);
        double dx = to.x - from.x, dy = to.y - from.y;
        const double d = std::sqrt(dx * dx + dy * dy);
        const double theta = std::atan2(dy, dx);
        node.path_x.push_back(node.x);
        node.path_y.push_back(node.y);
        extend_length = std::min(extend_length, d);
        const int n_expand = static_cast<int>(std::floor(extend_length / config_.path_resolution));
        for (int i = 0; i < n_expand; ++i) {
            node.x += config_.path_resolution * std::cos(theta);
            node.y += config_.path_resolution * std::sin(theta);
            node.path_x.push_back(node.x);
            node.path_y.push_back(node.y);
        }
        dx = to.x - node.x;
        dy = to.y - node.y;
        if (std::sqrt(dx * dx + dy * dy) <= config_.path_resolution) {
            node.path_x.push_back(to.x);
            node.path_y.push_back(to.y);
            node.x = to.x;
            node.y = to.y;
        }
        return node;
    }

    bool check_collision(const RRTNode& node) const {
        for (const auto& obs : obstacles_) {
            if (polyline_within(node.path_x, node.path_y, obs.x, obs.y,
                                obs.radius + config_.robot_radius)) {
                return false;
            }
        }
        return true;
    }

    std::vector<std::pair<double, double>> final_course(size_t goal_ind) const {
        std::vector<std::pair<double, double>> path{{goal_.x, goal_.y}};
        long i = static_cast<long>(goal_ind);
        while (i >= 0) {
            path.emplace_back(node_list_[i].x, node_list_[i].y);
            i = node_list_[i].parent;
        }
        std::reverse(path.begin(), path.end());
        return path;
    }

    RRTConfig config_;
    std::vector<CircleObstacle> obstacles_;
    double xmin_, xmax_, ymin_, ymax_;
    std::vector<RRTNode> node_list_;
    RRTNode goal_;
    std::mt19937_64& rng_;
};

double bench_rrt(int runs) {
    const std::vector<CircleObstacle> obstacles = {
        {5.0, 5.0, 1.0}, {3.0, 6.0, 2.0}, {3.0, 8.0, 2.0}, {3.0, 10.0, 2.0},
        {7.0, 5.0, 2.0}, {9.0, 5.0, 2.0}, {8.0, 10.0, 1.0},
    };
    const RRTConfig config;
    std::mt19937_64 rng(std::random_device{}());

    int found = 0;
    const auto start = Clock::now();
    for (int i = 0; i < runs; ++i) {
        RRTPlanner planner(obstacles, -2.0, 15.0, -2.0, 15.0, config, rng);
        auto path = planner.planning(0.0, 0.0, 6.0, 10.0);
        found += path ? 1 : 0;
        g_sink = g_sink + (path ? path->size() : 0);
    }
    const double ms = elapsed_ms(start) / runs;
    std::fprintf(stderr, "  [check] RRT success: %d/%d\n", found, runs);
    return ms;
}

// ---------------------------------------------------------------------------
// EKF
// ---------------------------------------------------------------------------

class EKFLocalizer {
public:
    EKFLocalizer() : x_(Eigen::Vector4d::Zero()), p_(Eigen::Matrix4d::Identity()) {
        q_ = Eigen::Matrix4d::Identity();
        q_(0, 0) = 0.1 * 0.1;
        q_(1, 1) = 0.1 * 0.1;
        const double deg = 1.0 * M_PI / 180.0;
        q_(2, 2) = deg * deg;
        q_(3, 3) = 0.1 * 0.1;
        r_ = Eigen::Matrix2d::Identity();
        h_ << 1, 0, 0, 0, 0, 1, 0, 0;
    }

    const Eigen::Vector4d& estimate(const Eigen::Vector2d& z, const Eigen::Vector2d& u, double dt) {
        const double yaw = x_(2), v = u(0);
        Eigen::Matrix4d jf;
        jf << 1, 0, -dt * v * std::sin(yaw), 0,
              0, 1, dt * v * std::cos(yaw), 0,
              0, 0, 1, 0,
              0, 0, 0, 0;
        Eigen::Vector4d x_pred(x_(0) + dt * v * std::cos(yaw), x_(1) + dt * v * std::sin(yaw),
                               x_(2) + dt * u(1), v);
        const Eigen::Matrix4d p_pred = jf * p_ * jf.transpose() + q_;

        const Eigen::Vector2d y = z - h_ * x_pred;
        const Eigen::Matrix2d s = h_ * p_pred * h_.transpose() + r_;
        const Eigen::Matrix<double, 4, 2> k = p_pred * h_.transpose() * s.inverse();
        x_ = x_pred + k * y;
        p_ = (Eigen::Matrix4d::Identity() - k * h_) * p_pred;
        return x_;
    }

    const Eigen::Vector4d& state() const { return x_; }
    const Eigen::Matrix4d& covariance() const { return p_; }

private:
    Eigen::Vector4d x_;
    Eigen::Matrix4d p_, q_;
    Eigen::Matrix2d r_;
    Eigen::Matrix<double, 2, 4> h_;
};

double bench_ekf(int steps) {
    EKFLocalizer ekf;
    const Eigen::Vector2d u(1.0, 0.1);
    const double dt = 0.1;

    const auto start = Clock::now();
    for (int i = 0; i < steps; ++i) {
        const double t = i * dt;
        const Eigen::Vector2d z(t + 0.01 * i, 0.005 * i);
        g_sink = g_sink + ekf.estimate(z, u, dt)(0);
    }
    return elapsed_ms(start);
}

// ---------------------------------------------------------------------------
// Cubic spline
// ---------------------------------------------------------------------------

class Spline {
public:
    Spline(const std::vector<double>& x, const std::vector<double>& y) : a_(y), x_(x) {
        const size_t nx = x.size();
        std::vector<double> h(nx - 1);
        for (size_t i = 0; i + 1 < nx; ++i) h[i] = x[i + 1] - x[i];

        Eigen::MatrixXd A = Eigen::MatrixXd::Zero(nx, nx);
        A(0, 0) = 1.0;
        for (size_t i = 0; i + 1 < nx; ++i) {
            if (i != nx - 2) A(i + 1, i + 1) = 2.0 * (h[i] + h[i + 1]);
            A(i + 1, i) = h[i];
            A(i, i + 1) = h[i];
        }
        A(0, 1) = 0.0;
        A(nx - 1, nx - 2) = 0.0;
        A(nx - 1, nx - 1) = 1.0;

        Eigen::VectorXd B = Eigen::VectorXd::Zero(nx);
        for (size_t i = 0; i + 2 < nx; ++i) {
            B(i + 1) = 3.0 * (a_[i + 2] - a_[i + 1]) / h[i + 1] - 3.0 * (a_[i + 1] - a_[i]) / h[i];
        }

        const Eigen::VectorXd c = A.inverse() * B;
        c_.assign(c.data(), c.data() + c.size());
        for (size_t i = 0; i + 1 < nx; ++i) {
            d_.push_back((c_[i + 1] - c_[i]) / (3.0 * h[i]));
            b_.push_back((a_[i + 1] - a_[i]) / h[i] - h[i] * (c_[i + 1] + 2.0 * c_[i]) / 3.0);
        }
    }

    double calc(double t) const {
        const size_t i = search_index(t);
        const double dx = t - x_[i];
        return a_[i] + b_[i] * dx + c_[i] * dx * dx + d_[i] * dx * dx * dx;
    }
    double calcd(double t) const {
        const size_t i = search_index(t);
        const double dx = t - x_[i];
        return b_[i] + 2.0 * c_[i] * dx + 3.0 * d_[i] * dx * dx;
    }
    double calcdd(double t) const {
        const size_t i = search_index(t);
        const double dx = t - x_[i];
        return 2.0 * c_[i] + 6.0 * d_[i] * dx;
    }

private:
    size_t search_index(double t) const { return bisect(t, 0, x_.size()); }
    size_t bisect(double t, size_t s, size_t e) const {
        const size_t mid = (s + e) / 2;
        if (t == x_[mid] || e - s <= 1) return mid;
        return t > x_[mid] ? bisect(t, mid, e) : bisect(t, s, mid);
    }

    std::vector<double> a_, b_, c_, d_, x_;
};

class Spline2D {
public:
    Spline2D(const std::vector<double>& x, const std::vector<double>& y)
        : s(calc_s(x, y)), sx_(s, x), sy_(s, y) {}

    std::pair<double, double> calc_position(double is) const { return {sx_.calc(is), sy_.calc(is)}; }
    double calc_yaw(double is) const { return std::atan2(sy_.calcd(is), sx_.calcd(is)); }
    double calc_curvature(double is) const {
        const double dx = sx_.calcd(is), ddx = sx_.calcdd(is);
        const double dy = sy_.calcd(is), ddy = sy_.calcdd(is);
        return (ddy * dx - ddx * dy) / std::pow(dx * dx + dy * dy, 1.5);
    }

    std::vector<double> s;

private:
    static std::vector<double> calc_s(const std::vector<double>& x, const std::vector<double>& y) {
        std::vector<double> out{0.0};
        for (size_t i = 0; i + 1 < x.size(); ++i) {
            out.push_back(out.back() + std::hypot(x[i + 1] - x[i], y[i + 1] - y[i]));
        }
        return out;
    }

    Spline sx_, sy_;
};

struct SplineCourse {
    std::vector<std::pair<double, double>> r;
    std::vector<double> ryaw, rk, s;
};

SplineCourse calc_spline_course(const std::vector<double>& x, const std::vector<double>& y,
                                double ds) {
    const Spline2D sp(x, y);
    const double s_end = sp.s.back();
    SplineCourse out;
    for (double is = 0.0; is < s_end; is += ds) {
        out.r.push_back(sp.calc_position(is));
        out.ryaw.push_back(sp.calc_yaw(is));
        out.rk.push_back(sp.calc_curvature(is));
        out.s.push_back(is);
    }
    return out;
}

double bench_cubic_spline(int runs) {
    const std::vector<double> x = {-2.5, 0.0, 2.5, 5.0, 7.5, 3.0, -1.0};
    const std::vector<double> y = {0.7, -6.0, 5.0, 6.5, 0.0, 5.0, -2.0};

    std::fprintf(stderr, "  [check] spline samples: %zu\n", calc_spline_course(x, y, 0.1).s.size());

    const auto start = Clock::now();
    for (int i = 0; i < runs; ++i) {
        const auto course = calc_spline_course(x, y, 0.1);
        g_sink = g_sink + course.s.size();
    }
    return elapsed_ms(start) / runs;
}

// Results used to check that implementations agree (scripts/evaluate_implementations.py).
std::vector<std::pair<const char*, double>> results(const std::string& algo) {
    if (algo == "a_star") {
        std::vector<double> ox, oy;
        create_grid_obstacles(ox, oy);
        const auto path = AStarPlanner(ox, oy, 1.0, 0.5).planning(10.0, 10.0, 90.0, 90.0).value();
        double len = 0.0;
        for (size_t i = 0; i + 1 < path.first.size(); ++i) {
            len += std::hypot(path.first[i + 1] - path.first[i], path.second[i + 1] - path.second[i]);
        }
        return {{"path_points", static_cast<double>(path.first.size())}, {"path_length", len}};
    }
    if (algo == "rrt") {
        const std::vector<CircleObstacle> obstacles = {
            {5.0, 5.0, 1.0}, {3.0, 6.0, 2.0}, {3.0, 8.0, 2.0}, {3.0, 10.0, 2.0},
            {7.0, 5.0, 2.0}, {9.0, 5.0, 2.0}, {8.0, 10.0, 1.0},
        };
        std::mt19937_64 rng(std::random_device{}());
        const int trials = 200;
        int found = 0;
        double total_len = 0.0;
        for (int t = 0; t < trials; ++t) {
            RRTPlanner planner(obstacles, -2.0, 15.0, -2.0, 15.0, RRTConfig{}, rng);
            if (auto path = planner.planning(0.0, 0.0, 6.0, 10.0)) {
                ++found;
                for (size_t i = 0; i + 1 < path->size(); ++i) {
                    total_len += std::hypot((*path)[i + 1].first - (*path)[i].first,
                                            (*path)[i + 1].second - (*path)[i].second);
                }
            }
        }
        return {{"success_rate", static_cast<double>(found) / trials},
                {"mean_path_length", total_len / std::max(found, 1)}};
    }
    if (algo == "ekf") {
        EKFLocalizer ekf;
        const Eigen::Vector2d u(1.0, 0.1);
        for (int i = 0; i < 1000; ++i) {
            ekf.estimate(Eigen::Vector2d(i * 0.1 + 0.01 * i, 0.005 * i), u, 0.1);
        }
        const Eigen::Vector4d& x = ekf.state();
        return {{"x", x(0)}, {"y", x(1)}, {"yaw", x(2)}, {"v", x(3)},
                {"trace_p", ekf.covariance().trace()}};
    }
    const std::vector<double> x = {-2.5, 0.0, 2.5, 5.0, 7.5, 3.0, -1.0};
    const std::vector<double> y = {0.7, -6.0, 5.0, 6.5, 0.0, 5.0, -2.0};
    const auto c = calc_spline_course(x, y, 0.1);
    double max_k = 0.0;
    for (double k : c.rk) max_k = std::max(max_k, std::abs(k));
    return {{"samples", static_cast<double>(c.s.size())}, {"x_100", c.r[100].first},
            {"y_100", c.r[100].second},  {"yaw_100", c.ryaw[100]},
            {"curvature_100", c.rk[100]}, {"max_abs_curvature", max_k}};
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string> all = {"a_star", "rrt", "ekf", "cubic_spline"};
    std::vector<std::string> selected = all;
    bool want_results = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--results") {
            want_results = true;
        } else if (arg == "--only" && i + 1 < argc) {
            const std::string algo = argv[++i];
            if (std::find(all.begin(), all.end(), algo) == all.end()) {
                std::fprintf(stderr, "unknown algorithm: %s\n", algo.c_str());
                return 2;
            }
            selected = {algo};
        }
    }

    if (want_results) {
        std::printf("algorithm,metric,value\n");
        for (const auto& algo : selected) {
            for (const auto& [metric, value] : results(algo)) {
                std::printf("%s,%s,%.12f\n", algo.c_str(), metric, value);
            }
        }
        return 0;
    }

    std::fprintf(stderr, "Running C++ speed benchmarks...\n");
    std::printf("algorithm,cpp_ms,runs\n");
    for (const auto& algo : selected) {
        double ms = 0.0;
        int runs = 0;
        if (algo == "a_star") {
            runs = 100;
            ms = bench_a_star(runs);
        } else if (algo == "rrt") {
            runs = 100;
            ms = bench_rrt(runs);
        } else if (algo == "ekf") {
            runs = 1000;
            ms = bench_ekf(runs);
        } else {
            runs = 1000;
            ms = bench_cubic_spline(runs);
        }
        std::fprintf(stderr, "  %s done: %.3f ms\n", algo.c_str(), ms);
        std::printf("%s,%.6f,%d\n", algo.c_str(), ms, runs);
    }
    return 0;
}
