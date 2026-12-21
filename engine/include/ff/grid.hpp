#pragma once
#include <cstdlib>
#include <vector>

namespace ff {

struct Cell {
  int x = 0, y = 0;
  friend bool operator==(Cell a, Cell b) { return a.x == b.x && a.y == b.y; }
  friend bool operator!=(Cell a, Cell b) { return !(a == b); }
};

// 4-connected occupancy grid. Coordinates must stay below 1024 (reservation keys pack 10 bits).
class Grid {
 public:
  Grid(int w, int h) : w_(w), h_(h), blocked_(static_cast<size_t>(w) * h, 0) {}
  int width() const { return w_; }
  int height() const { return h_; }
  int size() const { return w_ * h_; }
  bool inBounds(Cell c) const { return c.x >= 0 && c.y >= 0 && c.x < w_ && c.y < h_; }
  bool blocked(Cell c) const { return !inBounds(c) || blocked_[index(c)] != 0; }
  void setBlocked(Cell c, bool b = true) {
    if (inBounds(c)) blocked_[index(c)] = b;
  }
  int index(Cell c) const { return c.y * w_ + c.x; }
  Cell cell(int i) const { return {i % w_, i / w_}; }

  // Chebyshev dilation: every cell within `radius` of an obstacle becomes blocked.
  // Used to model robot footprint (radius in cells) for a point-robot planner.
  Grid inflated(int radius) const {
    Grid out(w_, h_);
    for (int y = 0; y < h_; ++y)
      for (int x = 0; x < w_; ++x) {
        if (!blocked({x, y})) continue;
        for (int dy = -radius; dy <= radius; ++dy)
          for (int dx = -radius; dx <= radius; ++dx) out.setBlocked({x + dx, y + dy});
      }
    return out;
  }

 private:
  int w_, h_;
  std::vector<unsigned char> blocked_;
};

inline int manhattan(Cell a, Cell b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }

}  // namespace ff
