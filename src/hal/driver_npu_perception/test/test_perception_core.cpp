#include <gtest/gtest.h>
#include <cmath>
#include "driver_npu_perception/perception_core.hpp"

using driver_npu_perception::core::Detection;
using driver_npu_perception::core::PerceptionCore;

class PerceptionCoreTest : public ::testing::Test {
 protected:
  void SetUp() override {
    cfg_.confidence_threshold = 0.5f;
    cfg_.min_bbox_area = 100;   // 10x10
    cfg_.image_width = 640;
    cfg_.image_height = 480;
    core.set_config(cfg_);
  }
  PerceptionCore core;
  PerceptionCore::Config cfg_;
};

TEST_F(PerceptionCoreTest, FiltersLowConfidence) {
  std::vector<Detection> raw = {
    {0, 0.9f, 100, 100, 200, 200, NAN},   // 保留
    {1, 0.3f, 100, 100, 200, 200, NAN},   // 丢弃（<0.5）
  };
  auto out = core.process(raw);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_FLOAT_EQ(out[0].confidence, 0.9f);
}

TEST_F(PerceptionCoreTest, ClampsOutOfBoundsBbox) {
  std::vector<Detection> raw = {
    {0, 0.9f, -50, -20, 700, 500, NAN},   // 越界
  };
  auto out = core.process(raw);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].x1, 0);
  EXPECT_EQ(out[0].y1, 0);
  EXPECT_EQ(out[0].x2, 639);   // width-1
  EXPECT_EQ(out[0].y2, 479);   // height-1
}

TEST_F(PerceptionCoreTest, DropsTinyBbox) {
  std::vector<Detection> raw = {
    {0, 0.9f, 100, 100, 105, 105, NAN},   // 5x5=25 < 100
  };
  auto out = core.process(raw);
  EXPECT_EQ(out.size(), 0u);
}

TEST_F(PerceptionCoreTest, SortedByConfidenceDesc) {
  std::vector<Detection> raw = {
    {0, 0.6f, 100, 100, 200, 200, NAN},
    {1, 0.95f, 100, 100, 200, 200, NAN},
    {2, 0.7f, 100, 100, 200, 200, NAN},
  };
  auto out = core.process(raw);
  ASSERT_EQ(out.size(), 3u);
  EXPECT_FLOAT_EQ(out[0].confidence, 0.95f);
  EXPECT_FLOAT_EQ(out[1].confidence, 0.7f);
  EXPECT_FLOAT_EQ(out[2].confidence, 0.6f);
}

TEST_F(PerceptionCoreTest, KeepsLargeValidBox) {
  std::vector<Detection> raw = {
    {0, 0.8f, 200, 200, 400, 400, 2.5f},   // 200x200 大框，距离 2.5m
  };
  auto out = core.process(raw);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_FLOAT_EQ(out[0].distance_m, 2.5f);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
