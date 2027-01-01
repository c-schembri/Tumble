#pragma once

#include <tumble/detail/contract.hpp>
#include <tumble/memory.hpp>
#include <concepts>
#include <memory>
#include <type_traits>
#include <utility>

// Callables for Tumble's public callbacks. They stand in for std::function, because including <functional> costs every
// user more than this header does.
namespace tumble::detail {

template <class Signature>
class Function;

/// Owns a callable. Copies share it, so it must be callable through a const reference.
template <class R, class... Arguments>
class Function<R(Arguments...)> {
public:
  Function() = default;

  template <class F>
    requires(!std::same_as<std::remove_cvref_t<F>, Function>) &&
              std::is_invocable_r_v<R, const std::decay_t<F> &, Arguments...>
  Function(F &&callable)
      : target_(detail::make_shared<std::decay_t<F>>(std::forward<F>(callable))), invoke_(&invoke<std::decay_t<F>>)
  {
  }

  explicit operator bool() const noexcept
  {
    return invoke_ != nullptr;
  }

  R operator()(Arguments... arguments) const
  {
    require(invoke_ != nullptr, "an empty callback was called");
    return invoke_(target_.get(), std::forward<Arguments>(arguments)...);
  }

private:
  template <class F>
  static R invoke(const void *target, Arguments... arguments)
  {
    return (*static_cast<const F *>(target))(std::forward<Arguments>(arguments)...);
  }

  std::shared_ptr<const void> target_;
  R (*invoke_)(const void *, Arguments...) = nullptr;
};

template <class Signature>
class FunctionRef;

/// Borrows a callable for the duration of one call.
template <class R, class... Arguments>
class FunctionRef<R(Arguments...)> {
public:
  template <class F>
    requires(!std::same_as<std::remove_cvref_t<F>, FunctionRef>) && std::is_invocable_r_v<R, F &, Arguments...>
  FunctionRef(F &&callable) noexcept
      : target_(const_cast<void *>(static_cast<const void *>(std::addressof(callable)))),
        invoke_(&invoke<std::remove_reference_t<F>>)
  {
  }

  R operator()(Arguments... arguments) const
  {
    return invoke_(target_, std::forward<Arguments>(arguments)...);
  }

private:
  template <class F>
  static R invoke(void *target, Arguments... arguments)
  {
    return (*static_cast<F *>(target))(std::forward<Arguments>(arguments)...);
  }

  void *target_;
  R (*invoke_)(void *, Arguments...);
};

} // namespace tumble::detail
