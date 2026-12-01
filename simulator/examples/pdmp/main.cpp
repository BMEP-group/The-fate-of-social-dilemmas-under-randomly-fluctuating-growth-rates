#include "engine.h"
#include "helpers.h"

#include <glm/glm.hpp>
#include <iostream>
#include <vector>

using Vec2 = glm::dvec2;
using namespace NC::Kinetic;

static constexpr Scalar MAX_SIM_TIME = 5000.f;
static constexpr Scalar MIN_PRECISION = 1e-3f;
/* standard parameters of the model */
struct ModelParams {
  Scalar a, b, eps, delta, rate;
  Scalar simTime;
  bool asymmetricNoise;
};
/* storing the state of the model in a pair of (x, h) */
struct BaseState {
  Vec2 value;

  void choose(BaseState const &begin, BaseState const &end,
              StateDistribution distribution) {
    switch (distribution) {
    case StateDistribution::kUniform:
    default:
      value[0] =
          RandomReal() * (end.value[0] - begin.value[0]) + begin.value[0];
      break;
    }

    value[1] = 0;
  }
};
/* the ordinary model */
template <typename State> class BaseModel {
public:
protected:
  Time t;           // current time
  Time tn;          // next jump time
  State s;          // current state
  ModelParams p;    // parameters
  Scalar precision; // precision for RK4
  Scalar timescale;
  Scalar simTime; // simulation time
  Scalar noise;   // +- 1 random or periodic noise

  static constexpr Vec2 dF(Vec2 in, BaseModel<State> *thisPtr, Scalar noise) {
    const auto x = in[0];
    const auto p = thisPtr->p;
    return Vec2{((p.a - p.b) * x + p.b + noise * p.eps) * x * (1 - x),
                Scalar{2} * p.rate};
  }

public:
  BaseModel(State const &initialState, ModelParams const &modelParams)
      : s{initialState}, p{modelParams} {
    // calculate the required timescale
    timescale =
        1.0f /
        std::min({std::abs(p.eps + p.a), std::abs(p.eps - p.a),
                  std::abs(p.eps + p.b), std::abs(p.eps - p.b),
                  std::abs((p.a - p.b) / (p.a - p.eps) / (p.b - p.eps)),
                  std::abs((p.a - p.b) / (p.a + p.eps) / (p.b + p.eps))});

    if (p.rate != 0) {
      simTime = 1000.f * std::max(timescale, 1.0 / p.rate);
      precision = std::min({Scalar{0.001}, timescale / Scalar{20.0},
                            Scalar{1.0 / p.rate / 20.0}});
    } else {
      // FIX for deterministic case: if rate is 0, then set epsilon to 0
      p.eps = 0;

      simTime = 1000.0 * timescale;
      precision = std::min(0.001, timescale / 20.0);
    }
    // clamp this shit
    simTime = std::min(MAX_SIM_TIME, simTime);
    precision = std::max(MIN_PRECISION, precision);
    if (modelParams.simTime > 0) {
      simTime = modelParams.simTime;
    }
    t = 0;
    tn = 0;
  }
  Time time() const { return t; }
  Time next() {
    Scalar dt = RandomExp(1);
    // get next jump time, min with simTime so we don't overshoot
    return std::min(simTime - t, dt);
  }

  State const &state() const { return s; }

  void jump() {
    // amount of noise in the current deterministic path, based on
    // stationary probabilities

    if (RandomReal() < (1 - p.delta) / 2) {
      noise = -1;
    } else if (p.asymmetricNoise) {
      noise = 0;
    } else {
      noise = 1;
    }
  }

  void step() {
    if (s.value[1] >= tn) {
      s.value[1] = 0;
      tn = next();
      jump();
    }
    s.value = Rk4Rule(dF, s.value, precision, this, noise);
    t += precision * Scalar{2} * p.rate; // g'(t) = 2*rate
  }

  bool done() const { return t >= simTime; }
};

/* state that stores the trajectory */
struct TrajectoryState : public BaseState {
  std::vector<Vec2> trajectory;
};

/* model for having the trajectory stored */
class TrajectoryModel : public BaseModel<TrajectoryState> {
private:
  Time lastSaveTime;
  static constexpr Time stepInterval = 0.1f;

public:
  TrajectoryModel(TrajectoryState const &initialState,
                  ModelParams const &modelParams)
      : BaseModel(initialState, modelParams) {
    lastSaveTime = 0;

    s.trajectory.reserve(BaseModel::simTime / stepInterval + 10);
  }

  void step() {
    BaseModel::step();
    if (t - lastSaveTime >= stepInterval) {
      s.trajectory.push_back(s.value);
      lastSaveTime = t;
    }
  }
};
/* state that stores the trajectory */
struct MeanHitTimeState : public BaseState {
  Time hitTime;
};
/* model for having mean hitting time stored */
class MeanHitTimeModel : public BaseModel<MeanHitTimeState> {

public:
  MeanHitTimeModel(MeanHitTimeState const &initialState,
                   ModelParams const &modelParams)
      : BaseModel(initialState, modelParams) {}

  bool condition() { return state().value[0] >= 0.99; }

  void step() {
    BaseModel::step();
    if (condition()) {
      s.hitTime = t;
      // force stop the simulation
      t = simTime + 1.0f;
    }
  }
};

class PrintObserver {
private:
  std::vector<float> results;

  float finalResult = 0.0f;
  float count = 0.0f;

public:
  bool save(BaseState const &state) {
    std::cout << state.value[0] << "\n";
    return true;
  }
  bool save(MeanHitTimeState const &state) {
    finalResult += state.hitTime;
    count += 1;
    return true;
  }
  void done() {
    if (count > 0) {
      std::cout << finalResult / count << "\n";
      count = 0;
    }
  }
};

int RunHistogram() {
  using ModelState = BaseState;
  using Model = BaseModel<ModelState>;

  EngineParameters params;
  params.numWorkers = std::jthread::hardware_concurrency() - 1;
  params.numMaxRunsPerWorker = 40;

  Engine<Model, ModelState, ModelParams, PrintObserver> engine{params};

  EngineInvocationParams<ModelState> invocationParams{};
  ModelParams modelParams;

  int n;
  std::cin >> n;
  while (n-- > 0) {
    std::cin >> modelParams.a >> modelParams.b >> modelParams.eps >>
        modelParams.asymmetricNoise >> modelParams.delta >> modelParams.rate >>
        modelParams.simTime;

    std::cin >> invocationParams.numInvocations;

    StateRange<ModelState> range = {};
    std::cin >> range.begin.value[0] >> range.end.value[0];
    invocationParams.initial = range;
    // invoke the simulations
    auto res = engine.Invoke(invocationParams, modelParams);
    if (res != EngineInvokeResult::kSuccess) {
      std::cerr << "Failed to invoke engine: " << static_cast<int>(res) << "\n";
      engine.WaitForAll();
      return -1;
    }
    engine.WaitForAll();
  }
  return 0;
}

int RunMFHT() {
  using ModelState = MeanHitTimeState;
  using Model = MeanHitTimeModel;

  EngineParameters params;
  params.numWorkers = std::jthread::hardware_concurrency() - 1;
  params.numMaxRunsPerWorker = 100;

  Engine<Model, ModelState, ModelParams, PrintObserver> engine{params};

  EngineInvocationParams<ModelState> invocationParams{};
  ModelParams modelParams;

  int n;
  std::cin >> n;
  while (n-- > 0) {
    std::cin >> modelParams.a >> modelParams.b >> modelParams.eps >>
        modelParams.asymmetricNoise >> modelParams.delta >> modelParams.rate >>
        modelParams.simTime;
    std::cin >> invocationParams.numInvocations;

    StateRange<ModelState> range = {};
    std::cin >> range.begin.value[0] >> range.end.value[0];
    invocationParams.initial = range;
    // invoke the simulations
    auto res = engine.Invoke(invocationParams, modelParams);
    if (res != EngineInvokeResult::kSuccess) {
      std::cerr << "Failed to invoke engine: " << static_cast<int>(res) << "\n";
      engine.WaitForAll();
      return -1;
    }
    engine.WaitForAll();
  }
  return 0;
}

int main(int argc, char *argv[]) {
  bool runHittime = false;
  for (int i = 1; i < argc; i++) {
    if (std::string(argv[i]) == "-mfht")
      runHittime = true;
  }

  if (runHittime) {
    return RunMFHT();
  } else {
    return RunHistogram();
  }
}
