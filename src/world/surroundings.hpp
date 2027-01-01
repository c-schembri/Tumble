#pragma once

#include "contacts/triangle_batch.hpp"
#include "core/scratch.hpp"
#include "world/world_impl.hpp"

namespace tumble {

/// Where a character comes close to an obstacle.
struct Touch {
  /// Unit vector from the obstacle to the character.
  Vec3 normal;
  f32 separation;
  /// On the obstacle.
  Vec3 point;
  /// The normal of the surface at the point, which differs from `normal` on edges and corners. The one facing up most
  /// when several meet there.
  Vec3 surface_normal;
  i32 collider;
};

/// What lies below a character.
struct Landing {
  /// How far it can sink.
  f32 distance;
  /// The collider is -1 when nothing below carries it.
  Touch ground;
};

/// Everything a character could meet during one move, gathered once so that the move never searches the world again.
/// All positions are relative to an origin near the character, which keeps them precise far away from that of the
/// world.
class Surroundings {
public:
  static constexpr i32 touch_limit = 24;

  Surroundings(const WorldImpl &world, const QueryFilter &filter, Vec3 origin, Vec3 up)
      : world_(world), filter_(filter), origin_(origin), up_(up)
  {
  }

  Surroundings(const Surroundings &) = delete;
  Surroundings &operator=(const Surroundings &) = delete;

  /// Makes everything inside of `region` known.
  void gather(const Aabb &region);

  bool covers(const Aabb &box) const
  {
    return region_.contains(box);
  }

  /// Finds what is closer to the character than `reach`. Returns the number of touches.
  i32 find_touches(const RoundCore &core, f32 reach, Touch (&touches)[touch_limit]) const;

  /// Lowers a sphere by up to `distance`. Ground carries it when its normal is at least as close to up as `cos_slope`.
  Landing lower(Vec3 center, f32 radius, f32 distance, f32 cos_slope) const;

private:
  struct Solid {
    i32 collider;
    Transform pose;
    Aabb bounds;
  };

  // The triangles of one surface.
  struct Patch {
    i32 collider;
    f32 cos_smooth;
    TriangleBatch triangles;
  };

  static constexpr i32 inline_obstacles = 64;
  static constexpr i32 inline_solids = 24;
  static constexpr i32 inline_patches = 12;

  void add_solid(i32 collider);
  void add_surface(i32 collider, const Aabb &region);
  Patch &add_patch(i32 collider, f32 cos_smooth);

  const Solid &solid(i32 index) const
  {
    return index < inline_solids ? solids_[index] : more_solids_[std::size_t(index - inline_solids)];
  }

  const Patch &patch(i32 index) const
  {
    return index < inline_patches ? patches_[index] : more_patches_[std::size_t(index - inline_patches)];
  }

  Vec3 flattest_normal(const Solid &solid, Vec3 point, Vec3 contact_normal) const;

  const WorldImpl &world_;
  const QueryFilter &filter_;
  Vec3 origin_;
  Vec3 up_;
  Aabb region_;
  i32 solid_count_ = 0;
  i32 patch_count_ = 0;
  Scratch<Solid, inline_solids> solids_;
  Scratch<Patch, inline_patches> patches_;
  // For what doesn't fit, which is rare.
  Array<Solid> more_solids_;
  Array<Patch> more_patches_;
};

} // namespace tumble
