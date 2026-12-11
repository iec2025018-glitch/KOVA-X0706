#include "masqiller_slope_planner/lattice_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <queue>
#include <thread>

namespace masqiller_slope_planner
{
namespace
{
constexpr double kRad2Deg = 180.0 / M_PI;
constexpr float kInf = std::numeric_limits<float>::infinity();
double ramp01(double v, double lo, double hi)
{
  if (hi <= lo) {
    return v >= hi ? 1.0 : 0.0;
  }
  return std::clamp((v - lo) / (hi - lo), 0.0, 1.0);
}

double angDiff(double a, double b)
{
  return std::fabs(std::remainder(a - b, 2.0 * M_PI));
}

double turnCost(const PlannerParams & p, double dang)
{
  return p.turn_cost * dang + (dang > 0.5 * M_PI + 1e-6 ? p.hairpin_cost : 0.0);
}

using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point t0)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

struct Dir
{
  int dx, dy;
  double ang;
};

/// primitive moves within `reach` cells, sorted by angle in [0, 2 pi): index(-v) = index(v) + D / 2
std::vector<Dir> makeDirs(int reach)
{
  reach = std::clamp(reach, 1, 8);
  std::vector<Dir> d;
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      if ((dx == 0 && dy == 0) || std::gcd(std::abs(dx), std::abs(dy)) != 1) {
        continue;
      }
      double a = std::atan2(static_cast<double>(dy), static_cast<double>(dx));
      if (a < 0.0) {
        a += 2.0 * M_PI;
      }
      d.push_back({dx, dy, a});
    }
  }
  std::sort(d.begin(), d.end(), [](const Dir & a, const Dir & b) {return a.ang < b.ang;});
  return d;
}

/// samples of one straight piece (shared by both travel directions)
struct PieceStats
{
  bool blocked{false};          // outside the map, or lethal / forbidden unknown outside the start zone
  bool zone{false};             // a sample lies within start_clear_radius of the start
  bool lethal_in_zone{false};
  int ns{0}, known{0}, est{0};   // known includes the estimated samples (fillUnknown)
  double sgx{0.0}, sgy{0.0}, scost{0.0};
  // per-sample (point gradient) extremes along the sampled direction u: hard limits are checked per point, like the
  // MPPI critic's per-segment midpoint (a window mean hides ~1 deg on curved ground)
  double max_along{-1e9}, min_along{1e9}, max_lat{0.0};
};

PieceStats samplePiece(
  const PlannerParams & p, const GradeMemory & grades, const CostView & cm, double ax, double ay, double bx,
  double by, double sx, double sy)
{
  PieceStats st;
  const double dx = bx - ax, dy = by - ay;
  const double len = std::hypot(dx, dy);
  const int n = std::max(1, static_cast<int>(std::ceil(len / std::max(p.sample_step, 1e-3) - 1e-9)));
  const double r2 = p.start_clear_radius * p.start_clear_radius;
  st.ns = n + 1;
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    const double x = ax + t * dx, y = ay + t * dy;
    const bool z = (x - sx) * (x - sx) + (y - sy) * (y - sy) <= r2;
    st.zone |= z;
    const int c = cm.at(x, y);
    if (c < 0) {
      st.blocked = true;
      return st;
    }
    if (c == 255) {
      if (!p.allow_unknown && !z) {
        st.blocked = true;
        return st;
      }
    } else if (c >= p.lethal_cost) {
      if (!z) {
        st.blocked = true;
        return st;
      }
      st.lethal_in_zone = true;
    } else {
      st.scost += c;
    }
    float gx, gy;
    bool est = false;
    if (grades.lookup(x, y, gx, gy, &est)) {
      st.sgx += gx;
      st.sgy += gy;
      ++st.known;
      st.est += est ? 1 : 0;
      if (len > 1e-9) {
        const double a = (gx * dx + gy * dy) / len;
        st.max_along = std::max(st.max_along, a);
        st.min_along = std::min(st.min_along, a);
        st.max_lat = std::max(st.max_lat, std::fabs(gx * dy - gy * dx) / len);
      }
    }
  }
  return st;
}

struct PieceEval
{
  bool valid{false};
  double cost{0.0};
  double along{0.0}, lateral{0.0};          // mean gradient
  double along_max{0.0}, lateral_max{0.0};  // worst sample
  double known{0.0};
  bool graded{false};
};

/// cost of travelling a sampled piece forwards (as sampled) or backwards: hard limits on the worst sample, soft cost
/// on the mean gradient of the known samples
PieceEval pieceCost(const PlannerParams & p, const PieceStats & st, double ux, double uy, double len, bool forward)
{
  PieceEval e;
  if (st.blocked) {
    return e;
  }
  bool violation = st.lethal_in_zone;
  const double graded_share = static_cast<double>(st.known) / std::max(st.ns, 1);   // measured + estimated
  e.known = static_cast<double>(st.known - st.est) / std::max(st.ns, 1);            // measured only
  double soft = 0.0;
  if (len > 1e-9 && st.known > 0) {
    // hard limits on every known sample (also on mostly unknown pieces)
    const double up_pt = std::atan(forward ? st.max_along : -st.min_along) * kRad2Deg;
    const double down_pt = std::atan(forward ? -st.min_along : st.max_along) * kRad2Deg;
    const double lat_pt = std::atan(st.max_lat) * kRad2Deg;
    e.along_max = up_pt;
    e.lateral_max = lat_pt;
    if (up_pt > p.uphill_max_deg || down_pt > p.downhill_max_deg || lat_pt > p.lateral_max_deg) {
      if (!st.zone) {
        return e;
      }
      violation = true;
    }
  }
  if (len > 1e-9 && st.known > 0 && graded_share >= p.min_known_fraction) {
    e.graded = true;
    const double mgx = st.sgx / st.known, mgy = st.sgy / st.known;
    e.along = std::atan(mgx * ux + mgy * uy) * kRad2Deg;
    e.lateral = std::atan(std::fabs(mgx * uy - mgy * ux)) * kRad2Deg;
    soft += p.uphill_weight * ramp01(e.along, p.uphill_soft_fraction * p.uphill_max_deg, p.uphill_max_deg);
    soft += p.downhill_weight * ramp01(-e.along, p.downhill_free_deg, p.downhill_max_deg);
    soft += p.lateral_weight * ramp01(e.lateral, p.lateral_free_deg, p.lateral_max_deg);
  }
  soft += p.unseen_cost * (1.0 - e.known);
  soft += p.costmap_weight * (st.scost / std::max(st.ns, 1)) / 252.0;
  if (violation) {
    soft += p.start_violation_cost;
  }
  e.valid = true;
  e.cost = len * (1.0 + soft);
  return e;
}

struct QItem
{
  float f;
  std::int32_t id;
  bool operator>(const QItem & o) const {return f > o.f;}
};
using MinHeap = std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>>;
}  // namespace

const char * statusName(Status s)
{
  switch (s) {
    case Status::kOk: return "ok";
    case Status::kStartOutside: return "start outside the map";
    case Status::kGoalOutside: return "goal outside the map";
    case Status::kGoalOccupied: return "goal occupied";
    case Status::kNoPath: return "no admissible path";
    case Status::kTimeout: return "timed out";
    case Status::kCancelled: return "cancelled";
  }
  return "?";
}

// ---------------------------------------------------------------- GradeMemory
void GradeMemory::configure(double res, double size_m)
{
  res_ = std::max(res, 1e-3);
  n_ = std::max(1, static_cast<int>(std::ceil(size_m / res_)));
  clear();
}

void GradeMemory::clear()
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  gx_.assign(static_cast<std::size_t>(n_) * n_, nan);
  gy_.assign(static_cast<std::size_t>(n_) * n_, nan);
  est_.clear();
  anchored_ = false;
}

std::size_t GradeMemory::known() const
{
  std::size_t k = 0;
  for (float v : gx_) {
    k += std::isfinite(v) ? 1 : 0;
  }
  return k;
}

void GradeMemory::recentre(double cx, double cy)
{
  const double half = 0.5 * n_ * res_;
  if (!anchored_) {
    ox_ = std::floor((cx - half) / res_) * res_;
    oy_ = std::floor((cy - half) / res_) * res_;
    anchored_ = true;
    return;
  }
  const int kx = static_cast<int>(std::lround((cx - half - ox_) / res_));
  const int ky = static_cast<int>(std::lround((cy - half - oy_) / res_));
  if (kx == 0 && ky == 0) {
    return;
  }
  est_.clear();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<float> ngx(gx_.size(), nan), ngy(gy_.size(), nan);
  for (int r = 0; r < n_; ++r) {
    const int orow = r + ky;
    if (orow < 0 || orow >= n_) {
      continue;
    }
    for (int c = 0; c < n_; ++c) {
      const int ocol = c + kx;
      if (ocol < 0 || ocol >= n_) {
        continue;
      }
      const std::size_t i = static_cast<std::size_t>(r) * n_ + c, j = static_cast<std::size_t>(orow) * n_ + ocol;
      ngx[i] = gx_[j];
      ngy[i] = gy_[j];
    }
  }
  gx_.swap(ngx);
  gy_.swap(ngy);
  ox_ += kx * res_;
  oy_ += ky * res_;
}

void GradeMemory::integrate(
  const std::vector<float> & x, const std::vector<float> & y, const std::vector<float> & gx,
  const std::vector<float> & gy)
{
  if (n_ <= 0) {
    configure(res_, 40.0);
  }
  const std::size_t n = std::min({x.size(), y.size(), gx.size(), gy.size()});
  double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
  for (std::size_t i = 0; i < n; ++i) {
    if (std::isfinite(x[i]) && std::isfinite(y[i])) {
      x0 = std::min(x0, static_cast<double>(x[i]));
      x1 = std::max(x1, static_cast<double>(x[i]));
      y0 = std::min(y0, static_cast<double>(y[i]));
      y1 = std::max(y1, static_cast<double>(y[i]));
    }
  }
  if (x1 < x0) {
    return;
  }
  const double ext = n_ * res_;
  if (!anchored_ || x0 < ox_ || y0 < oy_ || x1 >= ox_ + ext || y1 >= oy_ + ext) {
    recentre(0.5 * (x0 + x1), 0.5 * (y0 + y1));
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(x[i]) || !std::isfinite(y[i])) {
      continue;
    }
    const int c = static_cast<int>(std::floor((x[i] - ox_) / res_));
    const int r = static_cast<int>(std::floor((y[i] - oy_) / res_));
    if (c < 0 || r < 0 || c >= n_ || r >= n_) {
      continue;
    }
    const std::size_t k = static_cast<std::size_t>(r) * n_ + c;
    gx_[k] = gx[i];
    gy_[k] = gy[i];
  }
}

bool GradeMemory::lookup(double x, double y, float & gxo, float & gyo, bool * estimated) const
{
  if (estimated) {
    *estimated = false;
  }
  if (!anchored_) {
    return false;
  }
  const int c = static_cast<int>(std::floor((x - ox_) / res_));
  const int r = static_cast<int>(std::floor((y - oy_) / res_));
  if (c < 0 || r < 0 || c >= n_ || r >= n_) {
    return false;
  }
  const std::size_t i = static_cast<std::size_t>(r) * n_ + c;
  gxo = gx_[i];
  gyo = gy_[i];
  if (estimated && !est_.empty()) {
    *estimated = est_[i] != 0;
  }
  return std::isfinite(gxo) && std::isfinite(gyo);
}

std::size_t GradeMemory::fillUnknown(double radius_m, double min_share)
{
  const int k = static_cast<int>(std::lround(radius_m / res_));
  if (!anchored_ || k <= 0 || n_ <= 0) {
    return 0;
  }
  // summed-area tables of the known gradients and of the known count
  const int m = n_ + 1;
  std::vector<double> sx(static_cast<std::size_t>(m) * m, 0.0), sy(sx.size(), 0.0), sn(sx.size(), 0.0);
  for (int r = 0; r < n_; ++r) {
    double rx = 0.0, ry = 0.0, rn = 0.0;
    for (int c = 0; c < n_; ++c) {
      const std::size_t i = static_cast<std::size_t>(r) * n_ + c;
      if (std::isfinite(gx_[i]) && std::isfinite(gy_[i])) {
        rx += gx_[i];
        ry += gy_[i];
        rn += 1.0;
      }
      const std::size_t j = static_cast<std::size_t>(r + 1) * m + c + 1, u = static_cast<std::size_t>(r) * m + c + 1;
      sx[j] = sx[u] + rx;
      sy[j] = sy[u] + ry;
      sn[j] = sn[u] + rn;
    }
  }
  const double need = std::max(1.0, min_share * (2 * k + 1) * (2 * k + 1));
  if (est_.size() != gx_.size()) {
    est_.assign(gx_.size(), 0);
  }
  std::size_t filled = 0;
  for (int r = 0; r < n_; ++r) {
    const int r0 = std::max(0, r - k), r1 = std::min(n_, r + k + 1);
    for (int c = 0; c < n_; ++c) {
      const std::size_t i = static_cast<std::size_t>(r) * n_ + c;
      if (std::isfinite(gx_[i]) && std::isfinite(gy_[i])) {
        continue;
      }
      const int c0 = std::max(0, c - k), c1 = std::min(n_, c + k + 1);
      auto box = [&](const std::vector<double> & s) {
          return s[static_cast<std::size_t>(r1) * m + c1] - s[static_cast<std::size_t>(r0) * m + c1] -
                 s[static_cast<std::size_t>(r1) * m + c0] + s[static_cast<std::size_t>(r0) * m + c0];
        };
      const double cnt = box(sn);
      if (cnt < need) {
        continue;
      }
      gx_[i] = static_cast<float>(box(sx) / cnt);
      gy_[i] = static_cast<float>(box(sy) / cnt);
      est_[i] = 1;
      ++filled;
    }
  }
  return filled;
}

std::size_t GradeMemory::fillDisc(double cx, double cy, double radius_m, float gx, float gy)
{
  if (!anchored_ || radius_m <= 0.0 || !std::isfinite(gx) || !std::isfinite(gy)) {
    return 0;
  }
  if (est_.size() != gx_.size()) {
    est_.assign(gx_.size(), 0);
  }
  const int c0 = std::max(0, static_cast<int>(std::floor((cx - radius_m - ox_) / res_)));
  const int c1 = std::min(n_ - 1, static_cast<int>(std::floor((cx + radius_m - ox_) / res_)));
  const int r0 = std::max(0, static_cast<int>(std::floor((cy - radius_m - oy_) / res_)));
  const int r1 = std::min(n_ - 1, static_cast<int>(std::floor((cy + radius_m - oy_) / res_)));
  std::size_t filled = 0;
  for (int r = r0; r <= r1; ++r) {
    for (int c = c0; c <= c1; ++c) {
      const double x = ox_ + (c + 0.5) * res_ - cx, y = oy_ + (r + 0.5) * res_ - cy;
      const std::size_t i = static_cast<std::size_t>(r) * n_ + c;
      if (x * x + y * y > radius_m * radius_m || (std::isfinite(gx_[i]) && std::isfinite(gy_[i]))) {
        continue;
      }
      gx_[i] = gx;
      gy_[i] = gy;
      est_[i] = 1;
      ++filled;
    }
  }
  return filled;
}

// ---------------------------------------------------------------- CostView
int CostView::at(double x, double y) const
{
  const int mx = static_cast<int>(std::floor((x - ox) / res));
  const int my = static_cast<int>(std::floor((y - oy) / res));
  if (mx < 0 || my < 0 || mx >= w || my >= h) {
    return -1;
  }
  return cost[static_cast<std::size_t>(my) * w + mx];
}

// ---------------------------------------------------------------- segments
SegmentEval LatticePlanner::evalSegment(
  const PlannerParams & p, const GradeMemory & grades, const CostView & cm, double ax, double ay, double bx,
  double by, double sx, double sy)
{
  SegmentEval s;
  const double len = std::hypot(bx - ax, by - ay);
  s.len = len;
  if (len < 1e-9) {
    s.valid = cm.at(ax, ay) >= 0;
    s.known = 1.0;
    return s;
  }
  const double ux = (bx - ax) / len, uy = (by - ay) / len;
  const int np = std::max(1, static_cast<int>(std::ceil(len / std::max(p.grade_window, 0.05) - 1e-9)));
  s.valid = true;
  s.along_deg = -90.0;
  double known = 0.0;
  for (int k = 0; k < np; ++k) {
    const double t0 = static_cast<double>(k) / np, t1 = static_cast<double>(k + 1) / np;
    const PieceStats st = samplePiece(
      p, grades, cm, ax + t0 * (bx - ax), ay + t0 * (by - ay), ax + t1 * (bx - ax), ay + t1 * (by - ay), sx, sy);
    const PieceEval e = pieceCost(p, st, ux, uy, len / np, true);
    if (!e.valid) {
      s.valid = false;
      return s;
    }
    s.cost += e.cost;
    known += e.known;
    s.graded |= e.graded;
    if (e.known > 0.0) {
      s.along_deg = std::max(s.along_deg, e.along_max);
      s.lateral_deg = std::max(s.lateral_deg, e.lateral_max);
    }
  }
  if (s.along_deg < -89.0) {
    s.along_deg = 0.0;
  }
  s.known = known / np;
  return s;
}

// ---------------------------------------------------------------- planning
PlanResult LatticePlanner::plan(
  const GradeMemory & grades, const CostView & costmap, const Pose2 & start, const Pose2 & goal,
  const std::vector<std::pair<double, double>> * prev_path, const std::function<bool()> & cancelled) const
{
  const auto t0 = Clock::now();
  PlanResult r = search(p_, grades, costmap, start, goal, prev_path, cancelled, p_.max_planning_time);
  if (r.status == Status::kNoPath && p_.fallback_uphill_max_deg > p_.uphill_max_deg) {
    PlannerParams q = p_;
    q.uphill_max_deg = p_.fallback_uphill_max_deg;
    const double left = p_.max_planning_time - msSince(t0) / 1000.0;
    const std::string first = r.message;
    const std::size_t exp1 = r.expansions;
    r = search(q, grades, costmap, start, goal, prev_path, cancelled, left);
    r.used_fallback = true;
    r.expansions += exp1;
    r.message = "uphill " + std::to_string(p_.uphill_max_deg).substr(0, 4) + " deg: " + first + "; fallback " +
      std::to_string(q.uphill_max_deg).substr(0, 4) + " deg: " + (r.message.empty() ? statusName(r.status) :
      r.message);
  }
  r.ms_total = msSince(t0);
  return r;
}

namespace
{
/// densify the corner points P into r.path (yaw = travel direction, last = goal yaw) and fill the path stats
/// (point gradient at each path_resolution step midpoint, like the MPPI critic; the start zone is not counted)
void densify(
  const PlannerParams & p, const GradeMemory & grades, const CostView & cm, const Pose2 & start, const Pose2 & goal,
  const std::vector<std::pair<double, double>> & P, PlanResult & r)
{
  const double step = std::max(p.path_resolution, 1e-3);
  double unknown_len = 0.0, prev_a = 0.0;
  r.max_uphill_deg = r.max_downhill_deg = r.max_lateral_deg = 0.0;
  for (std::size_t i = 0; i + 1 < P.size(); ++i) {
    const double ax = P[i].first, ay = P[i].second, bx = P[i + 1].first, by = P[i + 1].second;
    const double len = std::hypot(bx - ax, by - ay);
    if (len < 1e-9) {
      continue;
    }
    const double a = std::atan2(by - ay, bx - ax);
    if (i > 0 && angDiff(a, prev_a) > 0.5 * M_PI + 1e-6) {
      ++r.hairpins;
    }
    prev_a = a;
    const SegmentEval s = LatticePlanner::evalSegment(p, grades, cm, ax, ay, bx, by, start.x, start.y);
    r.cost += s.valid ? s.cost : 0.0;
    r.length += len;
    const int n = std::max(1, static_cast<int>(std::ceil(len / step - 1e-9)));
    const double ux = (bx - ax) / len, uy = (by - ay) / len;
    for (int k = 0; k < n; ++k) {
      const double t = static_cast<double>(k) / n;
      r.path.push_back({ax + t * (bx - ax), ay + t * (by - ay), a});
      const double mx = ax + (k + 0.5) / n * (bx - ax), my = ay + (k + 0.5) / n * (by - ay);
      float gx, gy;
      bool est = false;
      const bool known = grades.lookup(mx, my, gx, gy, &est) && !est;   // stats on measured terrain only
      if (!known) {
        unknown_len += len / n;
      } else if ((mx - start.x) * (mx - start.x) + (my - start.y) * (my - start.y) >
        p.start_clear_radius * p.start_clear_radius)   // the start zone may break the limits
      {
        const double along = std::atan(gx * ux + gy * uy) * kRad2Deg;
        r.max_uphill_deg = std::max(r.max_uphill_deg, along);
        r.max_downhill_deg = std::max(r.max_downhill_deg, -along);
        r.max_lateral_deg = std::max(r.max_lateral_deg, std::atan(std::fabs(gx * uy - gy * ux)) * kRad2Deg);
      }
    }
  }
  r.path.push_back({P.back().first, P.back().second, goal.yaw});
  r.unknown_share = r.length > 0.0 ? unknown_len / r.length : 0.0;
}
}  // namespace

PlanResult LatticePlanner::search(
  const PlannerParams & p, const GradeMemory & grades, const CostView & cm, const Pose2 & start, const Pose2 & goal,
  const std::vector<std::pair<double, double>> * prev_path, const std::function<bool()> & cancelled,
  double budget_s) const
{
  const auto t0 = Clock::now();
  PlanResult r;
  r.uphill_limit_deg = p.uphill_max_deg;
  const double lr = std::max(p.lattice_res, 1e-3);
  const int MW = static_cast<int>(std::floor(cm.w * cm.res / lr));
  const int MH = static_cast<int>(std::floor(cm.h * cm.res / lr));
  if (MW < 2 || MH < 2) {
    r.status = Status::kStartOutside;
    r.message = "costmap too small";
    return r;
  }
  auto inMap = [&](double x, double y) {
      const int i = static_cast<int>(std::floor((x - cm.ox) / lr)), j = static_cast<int>(std::floor((y - cm.oy) / lr));
      return i >= 0 && j >= 0 && i < MW && j < MH;
    };
  if (!inMap(start.x, start.y)) {
    r.status = Status::kStartOutside;
    return r;
  }
  if (!inMap(goal.x, goal.y)) {
    r.status = Status::kGoalOutside;
    return r;
  }
  // start and goal within the start-clear zone: the limits are not binding there, a lattice detour (to approach the
  // goal along an admissible direction) would only make the robot circle around a goal it is already at
  if (std::hypot(goal.x - start.x, goal.y - start.y) <= p.start_clear_radius && cm.at(goal.x, goal.y) >= 0) {
    const std::vector<std::pair<double, double>> P{{start.x, start.y}, {goal.x, goal.y}};
    r.nodes = P;
    r.message = "goal within the start zone: direct";
    densify(p, grades, cm, start, goal, P, r);
    r.status = Status::kOk;
    return r;
  }
  // search region: start/goal box + margin, clipped to the costmap (lattice cells stay aligned to the costmap)
  int i0 = 0, j0 = 0, i1 = MW, j1 = MH;
  if (p.search_margin > 0.0) {
    const double m = p.search_margin;
    i0 = std::max(0, static_cast<int>(std::floor((std::min(start.x, goal.x) - m - cm.ox) / lr)));
    j0 = std::max(0, static_cast<int>(std::floor((std::min(start.y, goal.y) - m - cm.oy) / lr)));
    i1 = std::min(MW, static_cast<int>(std::ceil((std::max(start.x, goal.x) + m - cm.ox) / lr)) + 1);
    j1 = std::min(MH, static_cast<int>(std::ceil((std::max(start.y, goal.y) + m - cm.oy) / lr)) + 1);
  }
  const int W = i1 - i0, H = j1 - j0;
  const double lox = cm.ox + i0 * lr, loy = cm.oy + j0 * lr;
  auto cellOf = [&](double x, double y, int & i, int & j) {
      i = static_cast<int>(std::floor((x - lox) / lr));
      j = static_cast<int>(std::floor((y - loy) / lr));
      return i >= 0 && j >= 0 && i < W && j < H;
    };
  auto cx = [&](int i) {return lox + (i + 0.5) * lr;};
  auto cy = [&](int j) {return loy + (j + 0.5) * lr;};
  int si, sj, gi, gj;
  cellOf(start.x, start.y, si, sj);
  cellOf(goal.x, goal.y, gi, gj);
  const std::size_t N = static_cast<std::size_t>(W) * H;
  auto idx = [&](int i, int j) {return static_cast<std::int32_t>(j * W + i);};
  const std::vector<Dir> dirs = makeDirs(p.lattice_reach);
  const int D = static_cast<int>(dirs.size()), half = D / 2;

  // goal set: lattice cells within the tolerance whose centre is not lethal, seeded with their distance
  auto blocked = [&](double x, double y) {
      const int c = cm.at(x, y);
      return c < 0 || (c == 255 ? !p.allow_unknown : c >= p.lethal_cost);
    };
  // offset = cost of the final straight segment centre -> exact goal when it is admissible (the exact goal is then
  // appended), else 1 + start_violation_cost per m and the path ends at the cell (within the tolerance)
  std::vector<float> goal_off(N, kInf);
  std::vector<std::uint8_t> goal_append(N, 0);
  {
    const int k = static_cast<int>(std::ceil(p.goal_tolerance / lr)) + 1;
    int ngoal = 0;
    for (int j = std::max(0, gj - k); j <= std::min(H - 1, gj + k); ++j) {
      for (int i = std::max(0, gi - k); i <= std::min(W - 1, gi + k); ++i) {
        const double d = std::hypot(cx(i) - goal.x, cy(j) - goal.y);
        if ((i != gi || j != gj) && d > p.goal_tolerance) {
          continue;
        }
        if (blocked(cx(i), cy(j))) {
          continue;
        }
        const SegmentEval fin = evalSegment(p, grades, cm, cx(i), cy(j), goal.x, goal.y, start.x, start.y);
        if (fin.valid) {
          goal_off[idx(i, j)] = static_cast<float>(fin.cost);
          goal_append[idx(i, j)] = 1;
        } else {
          goal_off[idx(i, j)] = static_cast<float>(d * (1.0 + p.start_violation_cost));
        }
        ++ngoal;
      }
    }
    if (ngoal == 0) {
      r.status = Status::kGoalOccupied;
      r.message = "goal and every cell within " + std::to_string(p.goal_tolerance).substr(0, 4) + " m blocked";
      return r;
    }
  }

  // previous path (same goal): marks for the hysteresis discount
  std::vector<std::uint8_t> on_prev;
  if (prev_path && p.hysteresis > 0.0 && !prev_path->empty()) {
    on_prev.assign(N, 0);
    const int k = static_cast<int>(std::ceil(p.hysteresis_radius / lr));
    const double rr = p.hysteresis_radius * p.hysteresis_radius;
    for (const auto & q : *prev_path) {
      int pi, pj;
      if (!cellOf(q.first, q.second, pi, pj)) {
        continue;
      }
      for (int j = std::max(0, pj - k); j <= std::min(H - 1, pj + k); ++j) {
        for (int i = std::max(0, pi - k); i <= std::min(W - 1, pi + k); ++i) {
          if ((cx(i) - q.first) * (cx(i) - q.first) + (cy(j) - q.second) * (cy(j) - q.second) <= rr) {
            on_prev[idx(i, j)] = 1;
          }
        }
      }
    }
  }

  // edge costs E[cell * D + d]: each undirected pair is sampled once and costed for both travel directions
  std::vector<float> E(N * D, kInf);
  const double disc = 1.0 - std::clamp(p.hysteresis, 0.0, 0.5);
  auto edgeRows = [&](int jbeg, int jend) {
      for (int j = jbeg; j < jend; ++j) {
        for (int i = 0; i < W; ++i) {
          const std::int32_t a = idx(i, j);
          for (int d = 0; d < half; ++d) {
            const int i2 = i + dirs[d].dx, j2 = j + dirs[d].dy;
            if (i2 < 0 || j2 < 0 || i2 >= W || j2 >= H) {
              continue;
            }
            const double ax = cx(i), ay = cy(j), bx = cx(i2), by = cy(j2);
            const double len = std::hypot(bx - ax, by - ay);
            const double ux = (bx - ax) / len, uy = (by - ay) / len;
            const PieceStats st = samplePiece(p, grades, cm, ax, ay, bx, by, start.x, start.y);
            if (st.blocked) {
              continue;
            }
            const std::int32_t b = idx(i2, j2);
            const double f = (!on_prev.empty() && on_prev[a] && on_prev[b]) ? disc : 1.0;
            const PieceEval fw = pieceCost(p, st, ux, uy, len, true);
            if (fw.valid) {
              E[static_cast<std::size_t>(a) * D + d] = static_cast<float>(fw.cost * f);
            }
            const PieceEval bw = pieceCost(p, st, -ux, -uy, len, false);
            if (bw.valid) {
              E[static_cast<std::size_t>(b) * D + d + half] = static_cast<float>(bw.cost * f);
            }
          }
        }
      }
    };
  {
    const int nt = std::clamp(p.threads, 1, 16);
    if (nt == 1 || H < 2 * nt) {
      edgeRows(0, H);
    } else {
      std::vector<std::thread> th;
      for (int t = 0; t < nt; ++t) {
        th.emplace_back(edgeRows, H * t / nt, H * (t + 1) / nt);
      }
      for (auto & x : th) {
        x.join();
      }
    }
  }
  r.ms_edges = msSince(t0);

  // heuristic: backward Dijkstra from the goal set (exact 2D cost-to-go, turns ignored)
  const auto t1 = Clock::now();
  std::vector<float> Hc(N, kInf);
  {
    MinHeap q;
    for (std::size_t v = 0; v < N; ++v) {
      if (std::isfinite(goal_off[v])) {
        Hc[v] = goal_off[v];
        q.push({goal_off[v], static_cast<std::int32_t>(v)});
      }
    }
    while (!q.empty()) {
      const QItem it = q.top();
      q.pop();
      if (it.f > Hc[it.id]) {
        continue;
      }
      const int vi = it.id % W, vj = it.id / W;
      for (int d = 0; d < D; ++d) {
        const int ui = vi - dirs[d].dx, uj = vj - dirs[d].dy;
        if (ui < 0 || uj < 0 || ui >= W || uj >= H) {
          continue;
        }
        const std::int32_t u = idx(ui, uj);
        const float e = E[static_cast<std::size_t>(u) * D + d];
        if (!std::isfinite(e)) {
          continue;
        }
        const float nd = it.f + e;
        if (nd < Hc[u]) {
          Hc[u] = nd;
          q.push({nd, u});
        }
      }
    }
  }
  r.ms_heuristic = msSince(t1);
  const std::int32_t s0 = idx(si, sj);
  if (!std::isfinite(Hc[s0])) {
    r.status = Status::kNoPath;
    r.message = "no admissible route (2D search: every route breaks a grade / obstacle limit)";
    return r;
  }

  // A* over (cell, travel direction)
  const auto t2 = Clock::now();
  std::vector<float> tc(static_cast<std::size_t>(D) * D);
  for (int a = 0; a < D; ++a) {
    for (int b = 0; b < D; ++b) {
      tc[static_cast<std::size_t>(a) * D + b] = static_cast<float>(turnCost(p, angDiff(dirs[a].ang, dirs[b].ang)));
    }
  }
  std::vector<float> G(N * D, kInf);
  std::vector<std::int32_t> parent(N * D, -1);
  std::vector<std::uint8_t> closed(N * D, 0);
  MinHeap open;
  for (int h = 0; h < D; ++h) {
    const std::int32_t s = s0 * D + h;
    G[s] = 0.0f;
    open.push({Hc[s0], s});
  }
  float best = kInf;
  std::int32_t best_state = -1;
  std::size_t exp = 0;
  while (!open.empty() && open.top().f < best) {
    const QItem it = open.top();
    open.pop();
    if (closed[it.id]) {
      continue;
    }
    closed[it.id] = 1;
    ++exp;
    if ((exp & 4095) == 0) {
      if (cancelled && cancelled()) {
        r.status = Status::kCancelled;
        r.expansions = exp;
        return r;
      }
      if (exp > p.max_expansions || msSince(t0) / 1000.0 > budget_s) {
        r.status = Status::kTimeout;
        r.expansions = exp;
        r.message = "search budget exceeded (" + std::to_string(exp) + " expansions)";
        return r;
      }
    }
    const std::int32_t n = it.id / D;
    const int h = it.id % D;
    const float g = G[it.id];
    if (std::isfinite(goal_off[n]) && g + goal_off[n] < best) {
      best = g + goal_off[n];
      best_state = it.id;
    }
    const int ni = n % W, nj = n / W;
    const float * tch = &tc[static_cast<std::size_t>(h) * D];
    for (int d = 0; d < D; ++d) {
      const float e = E[static_cast<std::size_t>(n) * D + d];
      if (!std::isfinite(e)) {
        continue;
      }
      const std::int32_t m = idx(ni + dirs[d].dx, nj + dirs[d].dy);
      if (!std::isfinite(Hc[m])) {
        continue;
      }
      const std::int32_t s2 = m * D + d;
      const float ng = g + e + tch[d];
      if (ng < G[s2]) {
        G[s2] = ng;
        parent[s2] = it.id;
        open.push({ng + Hc[m], s2});
      }
    }
  }
  r.expansions = exp;
  r.ms_search = msSince(t2);
  if (best_state < 0) {
    r.status = Status::kNoPath;
    r.message = "no admissible route (lattice search)";
    return r;
  }

  // nodes -> points (exact start, cell centres, exact goal unless it is blocked)
  std::vector<std::int32_t> chain;
  for (std::int32_t s = best_state; s >= 0; s = parent[s]) {
    chain.push_back(s / D);
  }
  std::reverse(chain.begin(), chain.end());
  std::vector<std::pair<double, double>> P;
  P.emplace_back(start.x, start.y);
  for (std::size_t k = 1; k < chain.size(); ++k) {
    P.emplace_back(cx(chain[k] % W), cy(chain[k] / W));
  }
  if (goal_append[chain.back()] || P.size() == 1) {
    if (P.size() > 1 && std::hypot(P.back().first - goal.x, P.back().second - goal.y) < 1e-3) {
      P.back() = {goal.x, goal.y};
    } else {
      P.emplace_back(goal.x, goal.y);
    }
  }

  // any-angle shortcuts: cumulative cost of the node path incl. turns
  if (p.shortcut && P.size() > 2) {
    const std::size_t k = P.size();
    std::vector<double> cum(k, 0.0);
    double prev_ang = 0.0;
    for (std::size_t i = 1; i < k; ++i) {
      const SegmentEval s = evalSegment(
        p, grades, cm, P[i - 1].first, P[i - 1].second, P[i].first, P[i].second, start.x, start.y);
      const double a = std::atan2(P[i].second - P[i - 1].second, P[i].first - P[i - 1].first);
      const double turn = i > 1 ? turnCost(p, angDiff(a, prev_ang)) : 0.0;
      cum[i] = cum[i - 1] + (s.valid ? s.cost : 1e6) + turn;
      prev_ang = a;
    }
    std::vector<std::pair<double, double>> Q{P[0]};
    std::size_t i = 0;
    while (i + 1 < k) {
      std::size_t nxt = i + 1;
      const std::size_t jmax = std::min(k - 1, i + static_cast<std::size_t>(std::max(p.shortcut_window, 2)));
      for (std::size_t j = jmax; j >= i + 2; --j) {
        const SegmentEval s = evalSegment(
          p, grades, cm, P[i].first, P[i].second, P[j].first, P[j].second, start.x, start.y);
        if (s.valid && s.cost <= (cum[j] - cum[i]) * (1.0 + p.shortcut_slack) + 1e-9) {
          nxt = j;
          break;
        }
      }
      Q.push_back(P[nxt]);
      i = nxt;
    }
    P.swap(Q);
  }
  r.nodes = P;

  densify(p, grades, cm, start, goal, P, r);
  r.status = Status::kOk;
  return r;
}

}  // namespace masqiller_slope_planner
