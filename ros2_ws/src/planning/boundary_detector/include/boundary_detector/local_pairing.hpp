#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

namespace boundary_detector::local_pairing
{
struct Point
{
  double x;
  double y;
};

struct Candidate
{
  double forward;
  double lateral;
  double cost;
  std::size_t left_index;
  std::size_t right_index;
  double x;
  double y;
  double tangent_x;
  double tangent_y;
  Point left;
  Point right;
};

inline bool intersects(const Candidate & a, const Candidate & b)
{
  // 包围盒排除共线但分离的线段；端点接触、共线重叠也视为冲突。
  const auto separated = [](double p, double q, double r, double s) {
    return std::max(p, q) < std::min(r, s) || std::max(r, s) < std::min(p, q);
  };
  if (separated(a.left.x, a.right.x, b.left.x, b.right.x) ||
      separated(a.left.y, a.right.y, b.left.y, b.right.y)) {
    return false;
  }
  const auto side = [](const Candidate & line, const Point & p) {
    return (line.right.x - line.left.x) * (p.y - line.left.y) -
           (line.right.y - line.left.y) * (p.x - line.left.x);
  };
  return side(a, b.left) * side(a, b.right) <= 0.0 &&
         side(b, a.left) * side(b, a.right) <= 0.0;
}

inline std::vector<Candidate> selectPairs(
  std::vector<Candidate> & pairs, std::size_t left_count, std::size_t right_count)
{
  std::sort(pairs.begin(), pairs.end(), [](const Candidate & a, const Candidate & b) {
    return a.cost < b.cost;
  });
  const auto lookup = [&pairs](std::size_t left, std::size_t right) {
    return std::find_if(pairs.begin(), pairs.end(), [=](const Candidate & p) {
      return p.left_index == left && p.right_index == right;
    });
  };

  std::vector<bool> used_left(left_count, false);
  std::vector<bool> used_right(right_count, false);
  std::vector<Candidate> selected;
  for (const auto & pair : pairs) {
    if (used_left[pair.left_index] || used_right[pair.right_index]) continue;
    auto conflict = std::find_if(selected.begin(), selected.end(), [&](const Candidate & p) {
      return intersects(p, pair);
    });
    if (conflict == selected.end()) {
      selected.push_back(pair);
    } else {
      // 仅用已通过窗口、宽度等约束的候选交换右端点，连同中点和切向一起替换。
      const auto a = lookup(conflict->left_index, pair.right_index);
      const auto b = lookup(pair.left_index, conflict->right_index);
      if (a == pairs.end() || b == pairs.end() || intersects(*a, *b)) continue;
      // 两条替代线都不能穿过第三条已选线；失败时不占用新端点。
      const bool blocked = std::any_of(selected.begin(), selected.end(), [&](const Candidate & p) {
        return &p != &*conflict && (intersects(p, *a) || intersects(p, *b));
      });
      if (blocked) continue;
      *conflict = *a;
      selected.push_back(*b);
    }
    used_left[pair.left_index] = true;
    used_right[pair.right_index] = true;
  }
  return selected;
}
}  // namespace boundary_detector::local_pairing
