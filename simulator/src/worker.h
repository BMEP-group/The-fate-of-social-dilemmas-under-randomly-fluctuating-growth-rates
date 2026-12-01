
#ifndef NC_KINETIC_WORKER_H_
#define NC_KINETIC_WORKER_H_

#include <future>
#include <span>
#include <thread>
#include <variant>
#include <vector>

#include "traits.h"

namespace NC {
namespace Kinetic {

template <typename State>
  requires IsState<State>
struct StateRange {
  State begin, end;
  StateDistribution distribution;
};

template <typename State>
  requires IsState<State>
using InitialState = std::variant<StateRange<State>, State>;

// To have all templates of Worker have the same activeWorkers
class BaseWorker {
protected:
  inline static std::atomic_int activeWorkers{0};

public:
  static int ActiveCount() {
    return activeWorkers.load(std::memory_order_relaxed);
  }
};

template <typename Model, typename State, typename ModelParams>
  requires IsModel<Model, State, ModelParams>
class Worker : public BaseWorker {
public:
  using ResultType = std::span<State>;
  using FutureType = std::future<ResultType>;

private:
  std::jthread thread;
  std::promise<ResultType> promise;
  std::vector<State> results;

  void RunSome(std::stop_token token, InitialState<State> const &initialState,
               ModelParams const &modelParams, int numRuns) noexcept {

    activeWorkers++;

    for (int i = 0; i < numRuns; i++) {
      State state;
      if (std::holds_alternative<State>(initialState))
        state = std::get<State>(initialState);
      else {
        auto stateRange = std::get<StateRange<State>>(initialState);
        state.choose(stateRange.begin, stateRange.end, stateRange.distribution);
      }

      Model model{state, modelParams};

      while (!model.done()) {
        model.step();
        if (token.stop_requested()) {
          promise.set_exception(std::make_exception_ptr(std::exception()));
          return;
        }
      }

      results[i] = model.state();
    }

    promise.set_value(results);
    activeWorkers--;
  }

public:
  explicit Worker() {}

  Worker(const Worker &) = delete;
  auto operator=(const Worker &) = delete;

  FutureType Invoke(InitialState<State> const &initialState,
                    ModelParams const &modelParams, int numRuns) {
    promise = {};
    results.resize(numRuns);

    thread = std::jthread(
        [this](std::stop_token token, InitialState<State> const &initialState,
               ModelParams const &modelParams, int numRuns) {
          return RunSome(token, initialState, modelParams, numRuns);
        },
        initialState, modelParams, numRuns);
    return promise.get_future();
  }

  bool RequestStop() { return thread.request_stop(); }
};

} // namespace Kinetic
} // namespace NC
#endif // NC_KINETIC_WORKER_H_
