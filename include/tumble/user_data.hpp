#pragma once

#include <tumble/types.hpp>
#include <cstdint>
#include <type_traits>

namespace tumble {

/// Something of yours that an object carries: a number, such as the id of an entity, or a pointer.
///
///     Body body = world.create_body({.user_data = entity_id});
///     body.user_data().id();
///
///     Body body = world.create_body({.user_data = &tile});
///     body.user_data().pointer<Tile>();
class UserData {
public:
  constexpr UserData() = default;

  template <class T>
    requires(std::is_integral_v<T> || std::is_enum_v<T>)
  constexpr UserData(T id) : value_(u64(id))
  {
  }

  template <class T>
  UserData(T *pointer) : value_(reinterpret_cast<std::uintptr_t>(pointer))
  {
  }

  constexpr u64 id() const
  {
    return value_;
  }

  /// T must be the type of the pointer that was stored.
  template <class T>
  T *pointer() const
  {
    return reinterpret_cast<T *>(std::uintptr_t(value_));
  }

  /// False for 0, null pointers and when nothing was stored.
  constexpr explicit operator bool() const
  {
    return value_ != 0;
  }

  constexpr bool operator==(const UserData &) const = default;

private:
  u64 value_ = 0;
};

} // namespace tumble
