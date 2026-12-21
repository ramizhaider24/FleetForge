#pragma once
// Open-addressing hash set for 64-bit keys (linear probing, power-of-two capacity).
// Cache-friendlier and allocation-lighter than std::unordered_set for the planner's hot lookups.
#include <cstdint>
#include <vector>

namespace ff {
class FlatSet {
 public:
  explicit FlatSet(std::size_t initialCapacity = 64) { resize(initialCapacity); }
  bool insert(std::uint64_t key) {  // true if newly inserted
    if ((size_ + 1) * 2 > slots_.size()) resize(slots_.size() * 2);
    return place(key + 1);
  }
  bool contains(std::uint64_t key) const {
    const std::uint64_t k = key + 1;
    for (std::size_t i = hash(k) & mask_;; i = (i + 1) & mask_) {
      if (slots_[i] == k) return true;
      if (slots_[i] == 0) return false;
    }
  }
  std::size_t size() const { return size_; }

 private:
  static std::uint64_t hash(std::uint64_t x) {
    x ^= x >> 33;
    x *= 0xff51afd7ed558ccdull;
    x ^= x >> 33;
    x *= 0xc4ceb9fe1a85ec53ull;
    x ^= x >> 33;
    return x;
  }
  bool place(std::uint64_t k) {
    for (std::size_t i = hash(k) & mask_;; i = (i + 1) & mask_) {
      if (slots_[i] == k) return false;
      if (slots_[i] == 0) {
        slots_[i] = k;
        ++size_;
        return true;
      }
    }
  }
  void resize(std::size_t cap) {
    std::size_t c = 16;
    while (c < cap) c <<= 1;
    std::vector<std::uint64_t> old = std::move(slots_);
    slots_.assign(c, 0);
    mask_ = c - 1;
    size_ = 0;
    for (std::uint64_t k : old)
      if (k) place(k);
  }
  std::vector<std::uint64_t> slots_;
  std::size_t mask_ = 0, size_ = 0;
};
}  // namespace ff
