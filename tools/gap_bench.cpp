// Same sliding-window gap finder as maze_explorer.gap_offset(), in C++, on the same synthetic scans.
// Build: g++ -O2 -std=c++17 gap_bench.cpp -o gap_bench
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

struct Pt { double x, y; };

static std::vector<double> make_scan(int n, bool room) {
  std::vector<double> r(n);
  for (int k = 0; k < n; ++k) {
    double a = -M_PI + k * 2 * M_PI / n, c = std::cos(a), s = std::sin(a), best = 12.0;
    double wy[2] = {room ? 1.49 : 0.49, -0.49};
    for (double w : wy) if (s * w > 0) best = std::min(best, w / s);
    if (c > 0) best = std::min(best, 3.0 / c);
    if (room) {                                   // pillar r=0.1 at (0.5, 0)
      double b = -2 * 0.5 * c, cc = 0.25 - 0.01, disc = b * b - 4 * cc;
      if (disc >= 0) { double t = (-b - std::sqrt(disc)) / 2; if (t > 0) best = std::min(best, t); }
    }
    r[k] = best;
  }
  return r;
}

// returns: NAN = clear at `want` (green), +-o = slide to o, 1e9 = blocked
static double gap_offset(const std::vector<double>& ranges, double amin, double ainc, double yaw,
                         double ax, double ay, double lx, double ly, double ahead, double want,
                         double hw = 0.34, double omax = 0.5) {
  std::vector<double> rel; rel.reserve(ranges.size());
  for (size_t k = 0; k < ranges.size(); ++k) {     // scan -> world vectors -> (along, lateral)
    double r = ranges[k]; if (!std::isfinite(r)) continue;
    double a = yaw + amin + k * ainc, px = r * std::cos(a), py = r * std::sin(a);
    double al = px * ax + py * ay;
    if (al > -hw && al < ahead) rel.push_back(px * lx + py * ly);
  }
  auto free_at = [&](double o) { for (double l : rel) if (std::fabs(l - o) < hw) return false; return true; };
  if (free_at(want)) return NAN;
  int n = (int)std::lround(omax / 0.05);
  double best = 1e9;
  for (int k = -n; k <= n; ++k) {
    double o = k * 0.05;
    if (std::fabs(o - want) < std::fabs(best - want) && free_at(o)) best = o;
  }
  return best;
}

int main() {
  for (int n : {360, 500, 1000}) {
    for (bool room : {false, true}) {
      auto scan = make_scan(n, room);
      const int reps = 20000;
      double g = 0;
      auto t0 = std::chrono::steady_clock::now();
      for (int i = 0; i < reps; ++i)
        g = gap_offset(scan, -M_PI, 2 * M_PI / n, 0.0, 1, 0, 0, 1, 1.2, 0.0);
      double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / reps;
      std::printf("%5d pts  %-8s: sliding window %7.1f us  (%.3f ms)  result %s%.2f\n", n,
                  room ? "room" : "corridor", us, us / 1000, std::isnan(g) ? "clear " : "", std::isnan(g) ? 0.0 : g);
    }
  }
}
