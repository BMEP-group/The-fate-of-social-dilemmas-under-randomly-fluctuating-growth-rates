
#ifndef NC_KINETIC_TRAITS_H_
#define NC_KINETIC_TRAITS_H_

#include <concepts>

#include "types.h"

namespace NC {
namespace Kinetic {
template <typename T>
concept IsStateScalar = requires(T t) {
  { t.value } -> std::convertible_to<Scalar>;
  t.choose(t, t, StateDistribution{});
};

template <typename T>
concept IsStateVector = requires(T t) {
  { t.value[0] } -> std::convertible_to<Scalar>;
  t.choose(t, t, StateDistribution{});
};

template <typename T>
concept IsState = (IsStateScalar<T> || IsStateVector<T>);

template <typename T, typename State, typename Params>
concept IsModel =
    IsState<State> && requires(T t, const std::remove_reference_t<T> ct,
                               State state, Params params) {
      T{state, params};
      { ct.state() } -> std::convertible_to<State>;
      { ct.done() } -> std::same_as<bool>;
      t.step();
    };

template <typename T, typename State>
concept IsObserver = IsState<State> && requires(T observer, State state) {
  { observer.save(state) } -> std::convertible_to<bool>;
  observer.done();
};

template <typename T, typename State>
concept IsTrajectoryObserver = IsState<State> && IsObserver<T, State> &&
                               requires(T observer, State state, Time t) {
                                 observer.save_intermediate(state, int{}, t);
                                 observer.end_trajectory(state, int{});
                               };
} // namespace Kinetic
} // namespace NC
#endif // NC_KINETIC_TRAITS_H_
