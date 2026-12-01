#ifndef NC_KINETIC_ENGINE_H_
#define NC_KINETIC_ENGINE_H_

#include "traits.h"
#include "worker.h"
#include <list>
#include <queue>
#include <stdint.h>
#include <utility>

namespace NC {
namespace Kinetic {
enum class EngineInvokeResult {
  kSuccess,
  kParamError,
  kWait,
};

struct EngineParameters {
  int numWorkers;
  int numMaxRunsPerWorker;
};

template <typename State>
  requires IsState<State>
struct EngineInvocationParams {
  int numInvocations;
  InitialState<State> initial;
};

template <typename Model, typename State, typename ModelParams,
          typename Observer>
  requires IsModel<Model, State, ModelParams> && IsObserver<Observer, State>
class Engine {
private:
  using WorkerType = Worker<Model, State, ModelParams>;

  struct Invocation {
    Observer observer;
    int runsLeft;
    std::queue<typename WorkerType::FutureType> futures;
    std::list<WorkerType> workers;
  };

  std::list<Invocation> invocations;
  EngineParameters const params;

  bool stopRunning;

  void RetrieveResult(Observer &observer, WorkerType::FutureType future) {
    if (future.valid() == false) {
      return;
    }
    auto workerResults = future.get();
    for (auto &i : workerResults) {
      if (!observer.save(i)) {
        stopRunning = true;
        break;
      }
    }
  }

  void RetrieveAnyResult() {
    for (auto &invocation : invocations) {
      if (invocation.futures.empty() == false) {
        RetrieveSingleResult(invocation);
      }
    }
  }

  void RetrieveSingleResult(Invocation &invocation) {
    auto &futures = invocation.futures;
    auto future = std::move(futures.front());
    futures.pop();
    RetrieveResult(invocation.observer, std::move(future));

    if (futures.empty() && invocation.runsLeft <= 0) {
      invocation.observer.done();
    }
  }

  void RetrieveAllResults(Invocation &invocation) {
    auto &futures = invocation.futures;
    while (futures.empty() == false) {
      RetrieveSingleResult(invocation);
    }
  }

public:
  explicit Engine(EngineParameters const &engineParams)
      : params{engineParams}, stopRunning{false} {}

  EngineInvokeResult
  Invoke(EngineInvocationParams<State> const &invocationParams,
         ModelParams const &modelParams) {
    stopRunning = false;

    auto &invocation = invocations.emplace_back();
    invocation.runsLeft = invocationParams.numInvocations;

    while (invocation.runsLeft > 0 && !stopRunning) {
      if (WorkerType::ActiveCount() >= params.numWorkers) {
        RetrieveAnyResult();
      }
      auto &worker = invocation.workers.emplace_back();
      auto runs = std::min(invocation.runsLeft, params.numMaxRunsPerWorker);
      invocation.futures.push(
          worker.Invoke(invocationParams.initial, modelParams, runs));

      invocation.runsLeft -= runs;
    }

    return EngineInvokeResult::kSuccess;
  }

  bool TryStop() {
    for (auto &invocation : invocations) {
      for (auto &worker : invocation.workers) {
        if (!worker.RequestStop())
          return false;
      }
    }
    return true;
  }

  void WaitForAll() {
    for (auto &invocation : invocations) {
      RetrieveAllResults(invocation);
    }

    invocations.clear();
  }
};
} // namespace Kinetic
} // namespace NC

#endif // NC_KINETIC_ENGINE_H_
