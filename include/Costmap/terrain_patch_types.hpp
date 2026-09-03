// terrain_patch_types.hpp
#pragma once
#include <vector>
#include <limits>
#include <cmath>

#include <eigen3/Eigen/Dense>
#include <crawler_configuration_prediction/msg/polynomial_term.hpp>

struct Pose2D {
  double x{0.0}, y{0.0}, yaw{0.0};
};

struct JointAngles {
  double fl{0.0}, fr{0.0}, bl{0.0}, br{0.0};
};

struct ConvexEnvelopeSample {
  float x{0.0f};
  float y{0.0f};
  float elevation{std::numeric_limits<float>::quiet_NaN()};
  float upper_envelope{std::numeric_limits<float>::quiet_NaN()};
};

struct PatchResult {
  bool valid{false};

  // polynomial model
  std::vector<crawler_configuration_prediction::msg::PolynomialTerm> terms;
  double geometric_process_us{0.0};
  double polynomial_fit_us{0.0};
  // From the start of polynomial fitting through the completed configuration
  // prediction (body pose, flipper angles, and contact ratio).
  double fit_to_prediction_us{0.0};

  // Populated only when explicitly requested by an offline caller.  These are
  // the exact raw/support-surface pairs sampled by evaluate() immediately
  // before Polynomial fitting; normal online evaluation leaves this empty.
  std::vector<ConvexEnvelopeSample> convex_envelope_samples;

  // body terrain / attitude
  double z_contact{std::numeric_limits<double>::quiet_NaN()};
  double z_offset{std::numeric_limits<double>::quiet_NaN()};
  double z_body_center{std::numeric_limits<double>::quiet_NaN()};
  double dz_dx{std::numeric_limits<double>::quiet_NaN()};
  double dz_dy{std::numeric_limits<double>::quiet_NaN()};
  double pitch{std::numeric_limits<double>::quiet_NaN()};
  double roll{std::numeric_limits<double>::quiet_NaN()};
  double gradient_angle{std::numeric_limits<double>::quiet_NaN()};

  // flipper
  JointAngles flipper;

  // contact metrics
  double contact_ratio{std::numeric_limits<double>::quiet_NaN()};
  double stack_ratio{std::numeric_limits<double>::quiet_NaN()};

  int contact_count{0};
  int stack_count{0};
  int test_point_count{0};
};
