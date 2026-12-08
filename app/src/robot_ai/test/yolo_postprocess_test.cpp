#include "robot_ai/yolo_postprocess.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

int failures = 0;

#define CHECK(condition) do { \
  if (!(condition)) { \
    std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " #condition "\n"; \
    ++failures; \
  } \
} while (false)

bool near(float a, float b, float tolerance = 0.02f) {
  return std::fabs(a - b) <= tolerance;
}

struct Fixture {
  std::array<std::vector<float>, 9> storage;
  std::array<robot_ai::TensorView, 9> outputs;

  Fixture() {
    for (int branch = 0; branch < 3; ++branch) {
      const uint32_t grid = 4u >> branch;
      const uint32_t elements = grid * grid;
      storage[branch * 3].assign(64 * elements, 0.0f);
      storage[branch * 3 + 1].assign(80 * elements, 0.0f);
      storage[branch * 3 + 2].assign(elements, 1.0f);
      for (int kind = 0; kind < 3; ++kind) {
        auto& view = outputs[branch * 3 + kind];
        view.data = storage[branch * 3 + kind].data();
        view.dims = {1, kind == 0 ? 64u : (kind == 1 ? 80u : 1u), grid, grid};
        view.element_count = storage[branch * 3 + kind].size();
      }
    }
    setBox(0, 1, 1, 1, 0, 2, 1);
    setScore(0, 1, 1, 3, 0.9f);
  }

  void setScore(int branch, uint32_t x, uint32_t y, uint32_t cls, float value) {
    const uint32_t grid = outputs[branch * 3].dims[2];
    storage[branch * 3 + 1][cls * grid * grid + y * grid + x] = value;
  }

  void setBox(int branch, uint32_t x, uint32_t y, int left, int top, int right, int bottom) {
    const uint32_t grid = outputs[branch * 3].dims[2];
    const size_t offset = y * grid + x;
    const size_t plane = grid * grid;
    const int distances[4] = {left, top, right, bottom};
    for (int side = 0; side < 4; ++side) {
      for (int i = 0; i < 16; ++i) {
        storage[branch * 3][(side * 16 + i) * plane + offset] = -20.0f;
      }
      storage[branch * 3][(side * 16 + distances[side]) * plane + offset] = 20.0f;
    }
  }
};

bool run(Fixture& fixture, std::vector<robot_ai::Detection>& detections,
         robot_ai::LetterboxTransform transform = {0.8f, 0.8f, 0, 8}) {
  std::string error;
  return robot_ai::yolo_postprocess(
      fixture.outputs, transform, 32, 32, 40, 20, 0.5f, 0.45f, detections, error);
}

void testInverseLetterboxAndStableSoftmax() {
  Fixture fixture;
  // 大 logits 仍必须得到相同结果，不能直接 exp(10020) 溢出。
  for (float& value : fixture.storage[0]) value += 10000.0f;
  std::vector<robot_ai::Detection> detections;
  CHECK(run(fixture, detections));
  CHECK(detections.size() == 1);
  if (detections.size() == 1) {
    const auto& d = detections[0];
    // 模型框 [4,12]-[28,20]，去上 padding=8、除 scale=.8 后为 [5,5]-[35,15]。
    CHECK(near(d.x1, 5.0f));
    CHECK(near(d.y1, 5.0f));
    CHECK(near(d.x2, 35.0f));
    CHECK(near(d.y2, 15.0f));
    CHECK(d.class_id == 3);
    CHECK(near(d.confidence, 0.9f));
  }
}

void testNmsAndNonFiniteRejection() {
  Fixture fixture;
  // 相邻网格构造同一个框，较低置信度候选应被 NMS 抑制。
  fixture.setBox(0, 2, 1, 2, 0, 1, 1);
  fixture.setScore(0, 2, 1, 3, 0.8f);
  fixture.setScore(0, 3, 3, 4, std::numeric_limits<float>::quiet_NaN());
  std::vector<robot_ai::Detection> detections;
  CHECK(run(fixture, detections));
  CHECK(detections.size() == 1);
  CHECK(!detections.empty() && near(detections[0].confidence, 0.9f));
}

void testShapeSizeAndStrideValidation() {
  Fixture fixture;
  std::vector<robot_ai::Detection> detections;
  fixture.outputs[0].dims[1] = 60;
  CHECK(!run(fixture, detections));

  fixture = Fixture();
  fixture.outputs[1].element_count -= 1;
  CHECK(!run(fixture, detections));

  fixture = Fixture();
  fixture.outputs[0].width_stride = 3;
  CHECK(!run(fixture, detections));

  // 有效 W stride=5：重新排布 box tensor，padding float 不参与解码。
  fixture = Fixture();
  const uint32_t grid = 4;
  std::vector<float> padded(64 * grid * 5, -1000.0f);
  for (uint32_t c = 0; c < 64; ++c) {
    for (uint32_t y = 0; y < grid; ++y) {
      for (uint32_t x = 0; x < grid; ++x) {
        padded[(c * grid + y) * 5 + x] = fixture.storage[0][(c * grid + y) * grid + x];
      }
    }
  }
  fixture.storage[0].swap(padded);
  fixture.outputs[0].data = fixture.storage[0].data();
  fixture.outputs[0].element_count = fixture.storage[0].size();
  fixture.outputs[0].width_stride = 5;
  CHECK(run(fixture, detections));
  CHECK(detections.size() == 1);
}

void testInvalidTransformAndNhwcConfusion() {
  Fixture fixture;
  std::vector<robot_ai::Detection> detections;
  robot_ai::LetterboxTransform bad{std::numeric_limits<float>::quiet_NaN(), 0.8f, 0, 8};
  CHECK(!run(fixture, detections, bad));

  fixture = Fixture();
  // NHWC 形态 [1,H,W,C] 不应被当成 NCHW 猜测转换。
  fixture.outputs[0].dims = {1, 4, 4, 64};
  CHECK(!run(fixture, detections));
}

}  // namespace

int main() {
  testInverseLetterboxAndStableSoftmax();
  testNmsAndNonFiniteRejection();
  testShapeSizeAndStrideValidation();
  testInvalidTransformAndNhwcConfusion();
  if (failures == 0) std::cout << "robot_ai YOLO postprocess tests passed\n";
  return failures == 0 ? 0 : 1;
}
