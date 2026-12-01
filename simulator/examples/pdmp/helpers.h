
#ifndef NC_KINETIC_EXAMPLES_HELPERS_H_
#define NC_KINETIC_EXAMPLES_HELPERS_H_

#include "types.h"
#include <random>

using NC::Kinetic::Scalar;

static Scalar RandomReal() {
  thread_local std::mt19937_64 rng(std::random_device{}());
  thread_local std::uniform_real_distribution<float> dist;
  return dist(rng);
}

static Scalar RandomExp(float param) {
  thread_local std::mt19937_64 rng(std::random_device{}());
  thread_local std::exponential_distribution<float> dist{param};
  return dist(rng);
}

template <typename T, typename Callable, typename Real, typename... Args>
static constexpr inline T Rk4Rule(Callable fn, T x0, Real dh, Args... args) {
  const auto k1 = fn(x0, args...) * dh;
  const auto k2 = fn(x0 + Real{0.5} * k1, args...) * dh;
  const auto k3 = fn(x0 + Real{0.5} * k2, args...) * dh;
  const auto k4 = fn(x0 + k3, args...) * dh;

  return x0 + (k1 + Real{2} * k2 + Real{2} * k3 + k4) / Real{6};
}

#endif
