#include <gtest/gtest.h>

#include "boundary_detector/local_pairing.hpp"

namespace boundary_detector::local_pairing
{
namespace
{
Candidate makePair(std::size_t i, std::size_t j, Point left, Point right, double cost)
{
  return {0, 0, cost, i, j, (left.x + right.x) / 2, (left.y + right.y) / 2,
    0, 0, left, right};
}

TEST(LocalPairing, Track9Frame136)
{
  // 记录帧的坐标与代价，黄桶倒序存放，正确配对不能依赖索引顺序。
  const Point blue75{-57.4646, -34.5295}, blue76{-59.0501, -32.9134};
  const Point yellow74{-54.989, -32.3321}, yellow75{-54.8583, -30.0393};
  std::vector<Candidate> pairs{
    makePair(0, 0, blue75, yellow75, 3.84807),
    makePair(1, 1, blue76, yellow74, 8.76028),
    makePair(0, 1, blue75, yellow74, 3.95837),
    makePair(1, 0, blue76, yellow75, 8.65462)};
  ASSERT_TRUE(intersects(pairs[0], pairs[1]));
  const auto selected = selectPairs(pairs, 2, 2);
  ASSERT_EQ(2u, selected.size());
  EXPECT_FALSE(intersects(selected[0], selected[1]));
  for (const auto & p : selected) {
    EXPECT_EQ(1u - p.left_index, p.right_index);
    EXPECT_DOUBLE_EQ(p.x, (p.left.x + p.right.x) / 2);
    EXPECT_DOUBLE_EQ(p.y, (p.left.y + p.right.y) / 2);
  }
}

TEST(LocalPairing, MissingReplacementLeavesEndpointsAvailable)
{
  std::vector<Candidate> pairs{
    makePair(0, 0, {0, 2}, {2, -2}, 1),
    makePair(1, 1, {2, 2}, {0, -2}, 2),
    makePair(0, 1, {0, 2}, {0, -2}, 3),
    makePair(1, 2, {2, 2}, {4, -2}, 4),
    makePair(2, 1, {-2, 2}, {0, -2}, 5)};
  const auto selected = selectPairs(pairs, 3, 3);
  ASSERT_EQ(3u, selected.size());
  EXPECT_EQ(0u, selected[0].right_index);
  EXPECT_EQ(2u, selected[1].right_index);
  EXPECT_EQ(1u, selected[2].right_index);
}

TEST(LocalPairing, ReplacementCannotCutAnotherSection)
{
  // 第三条线与原低代价斜线分离，但会穿过交换后的左侧竖线。
  std::vector<Candidate> pairs{
    makePair(2, 2, {-2, -1}, {1, -1}, 1.5),
    makePair(0, 0, {0, 2}, {2, -2}, 1),
    makePair(1, 1, {2, 2}, {0, -2}, 2),
    makePair(0, 1, {0, 2}, {0, -2}, 3),
    makePair(1, 0, {2, 2}, {2, -2}, 4)};
  const auto selected = selectPairs(pairs, 3, 3);
  ASSERT_EQ(2u, selected.size());
  EXPECT_FALSE(intersects(selected[0], selected[1]));
  EXPECT_EQ(0u, selected[0].right_index);
}
}  // namespace
}  // namespace boundary_detector::local_pairing
