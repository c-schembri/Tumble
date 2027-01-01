#include "world/surroundings.hpp"

// Characters move without forces: go where the velocity leads, then step back out of whatever is in the way. Each step
// of that is shorter than the radius, so that nothing thin is ever skipped.
namespace tumble {
namespace {

class CharacterMove {
public:
  CharacterMove(const WorldImpl &world, const CharacterOptions &options, const CharacterState &state)
      : world_(world), options_(options), state_(state),
        surroundings_(world, options.filter, state.position, options.up)
  {
    cos_slope_ = detail::sine_cosine(options.max_slope).cosine;
    low_ = options.up * options.radius;
    high_ = options.up * std::max(options.height - options.radius, options.radius);
  }

  CharacterState run(f32 seconds);

private:
  // Overlaps up to this depth are left alone.
  static constexpr f32 tolerance = 1e-5f;
  // Deeper ones, as a fraction of the radius, mean that the character doesn't fit.
  static constexpr f32 overlap_limit = 0.02f;

  // The result of going somewhere and sliding along what is in the way.
  struct Slide {
    static constexpr i32 wall_limit = 4;

    Vec3 position;
    // Whether the character fits there.
    bool fits = false;
    bool hit_ceiling = false;
    // Directions away from what is in the way.
    Vec3 walls[wall_limit];
    i32 wall_count = 0;

    void add_wall(Vec3 normal)
    {
      for (i32 i = 0; i < wall_count; i++) {
        if (dot(walls[i], normal) > 0.999f) {
          return;
        }
      }
      if (wall_count < wall_limit) {
        walls[wall_count++] = normal;
      }
    }
  };

  f32 height_of(Vec3 v) const
  {
    return dot(v, options_.up);
  }

  Vec3 horizontal(Vec3 v) const
  {
    return v - options_.up * height_of(v);
  }

  RoundCore core_at(Vec3 position) const
  {
    RoundCore core;
    core.points[0] = position + low_;
    core.points[1] = position + high_;
    core.radius = options_.radius;
    core.count = options_.height > options_.radius * 2.001f ? 2 : 1;
    return core;
  }

  i32 find_touches(Vec3 position, Touch (&touches)[Surroundings::touch_limit]) const
  {
    return surroundings_.find_touches(core_at(position), 0.02f * options_.radius, touches);
  }

  f32 longest_step() const
  {
    return 0.75f * options_.radius;
  }

  // How far the surface of the character can get from where a step of this length should have taken its centre.
  f32 widest_detour(f32 step_length) const
  {
    return step_length + 1.25f * options_.radius;
  }

  bool is_overlapping(Vec3 position) const;
  void gather_around(Vec3 position, f32 distance);
  bool carries(const Touch &touch, f32 floor) const;
  bool escape(const Touch &touch, f32 floor, Vec3 position, Vec3 &shift, Slide &slide) const;
  Slide slide_to(Vec3 target, f32 floor) const;
  std::optional<Slide> climb_stair(Vec3 movement) const;
  Vec3 without_climbing(Vec3 movement) const;
  void follow_ground(f32 distance);
  bool advance(Vec3 movement);
  void finish();

  const WorldImpl &world_;
  const CharacterOptions &options_;
  CharacterState state_;
  Surroundings surroundings_;
  f32 cos_slope_;
  // The ends of the core above the position.
  Vec3 low_;
  Vec3 high_;
  // Relative to the start.
  Vec3 position_{};
  bool is_walking_ = false;
  bool is_rising_ = false;
  Slide last_slide_;
};

// The region also covers the stairs and the ground that a move of this length may lead to.
void CharacterMove::gather_around(Vec3 position, f32 distance)
{
  const Vec3 up = options_.up;
  Aabb region{position, position};
  region.add(position + up * (options_.height + options_.step_height));
  region.add(position - up * options_.ground_snap);
  surroundings_.gather(region.expanded(distance + widest_detour(std::min(distance, longest_step()))));
}

bool CharacterMove::is_overlapping(Vec3 position) const
{
  Touch touches[Surroundings::touch_limit];
  const i32 count = find_touches(position, touches);
  return std::any_of(touches, touches + count, [&](const Touch &touch) {
    return touch.separation < -overlap_limit * options_.radius;
  });
}

// Whether the character can stand where it touches something. `floor` is the height it started from.
bool CharacterMove::carries(const Touch &touch, f32 floor) const
{
  if (is_rising_ || height_of(touch.surface_normal) < cos_slope_) {
    return false;
  }

  const f32 alignment = height_of(touch.normal);
  if (alignment >= cos_slope_) {
    return true;
  }
  // On an edge, the round end of the capsule touches flat ground at any angle.
  if (is_walking_) {
    return alignment > 0.05f && height_of(touch.point) <= floor + options_.step_height;
  }
  return alignment > 0.5f;
}

// Adds to `shift` what takes the character out of one obstacle.
bool CharacterMove::escape(const Touch &touch, f32 floor, Vec3 position, Vec3 &shift, Slide &slide) const
{
  const f32 depth = -touch.separation - dot(touch.normal, shift);
  if (depth <= tolerance) {
    return false;
  }

  const Vec3 up = options_.up;
  const f32 alignment = height_of(touch.normal);
  if (carries(touch, floor)) {
    // Ground only lifts, so that walking uphill is as fast as on flat ground and standing on a slope doesn't slide.
    const bool is_edge = alignment < cos_slope_;
    if (!is_edge) {
      shift += up * (depth / alignment);
      return true;
    }
    const Vec3 to_center = position + shift + low_ - touch.point;
    const f32 squared_distance = length_squared(horizontal(to_center));
    const f32 squared_rise = std::max(0.0f, options_.radius * options_.radius - squared_distance);
    const f32 rise = std::sqrt(squared_rise) - height_of(to_center);
    shift += up * std::max(rise, 0.0f);
    return rise > tolerance;
  }

  // On the ground everything else is a wall, even when it leans.
  const Vec3 sideways = horizontal(touch.normal);
  const f32 sideways_length = length(sideways);
  const bool is_wall = is_walking_ && sideways_length > 0.05f;
  const Vec3 direction = is_wall ? sideways / sideways_length : touch.normal;
  shift += direction * (depth / dot(direction, touch.normal));
  slide.add_wall(direction);
  slide.hit_ceiling |= alignment < -0.3f;
  return true;
}

CharacterMove::Slide CharacterMove::slide_to(Vec3 target, f32 floor) const
{
  constexpr i32 round_limit = 6;
  constexpr i32 pass_limit = 8;
  Slide slide;
  slide.position = target;
  f32 deepest = 0;
  for (i32 round = 0; round < round_limit; round++) {
    Touch touches[Surroundings::touch_limit];
    const i32 count = find_touches(slide.position, touches);
    deepest = 0;
    for (i32 i = 0; i < count; i++) {
      deepest = std::max(deepest, -touches[i].separation);
    }
    if (deepest <= tolerance) {
      slide.fits = true;
      return slide;
    }

    Vec3 shift{};
    for (i32 pass = 0; pass < pass_limit; pass++) {
      bool has_moved = false;
      for (i32 i = 0; i < count; i++) {
        has_moved |= escape(touches[i], floor, slide.position, shift, slide);
      }
      if (!has_moved) {
        break;
      }
    }
    slide.position += shift;

    // Whatever takes it farther away than it came is no way out but a leap.
    const Vec3 detour = horizontal(slide.position - target);
    const f32 distance = length(detour);
    const f32 limit = length(target - position_) + 0.25f * options_.radius;
    if (distance > limit) {
      slide.position += detour * (limit / distance - 1);
      return slide;
    }
  }
  slide.fits = deepest < overlap_limit * options_.radius;
  return slide;
}

// Lifts the character, moves it forward and puts it down again. Empty when there is no stair.
std::optional<CharacterMove::Slide> CharacterMove::climb_stair(Vec3 movement) const
{
  const f32 step = options_.step_height;
  const Vec3 raised = position_ + options_.up * step;
  if (is_overlapping(raised)) {
    return {};
  }

  Slide slide = slide_to(raised + movement, height_of(position_));
  if (!slide.fits) {
    return {};
  }
  const Landing landing = surroundings_.lower(slide.position + low_, options_.radius, step, cos_slope_);
  const bool is_too_high = height_of(landing.ground.point) > height_of(position_) + step + 0.001f;
  if (landing.ground.collider < 0 || is_too_high) {
    return {};
  }
  slide.position -= options_.up * landing.distance;
  return slide;
}

// Keeps a falling character from using its speed to run up what is too steep to walk on.
Vec3 CharacterMove::without_climbing(Vec3 movement) const
{
  Touch touches[Surroundings::touch_limit];
  const i32 count = find_touches(position_, touches);
  for (i32 i = 0; i < count; i++) {
    const Touch &touch = touches[i];
    const bool is_steep = height_of(touch.normal) > 0.01f && height_of(touch.surface_normal) < cos_slope_;
    if (!is_steep) {
      continue;
    }
    const Vec3 outward = normalize(horizontal(touch.normal));
    movement -= outward * std::min(dot(movement, outward), 0.0f);
  }
  return movement;
}

void CharacterMove::follow_ground(f32 distance)
{
  const Landing landing = surroundings_.lower(position_ + low_, options_.radius, distance, cos_slope_);
  state_.on_ground = landing.ground.collider >= 0;
  is_walking_ = state_.on_ground;
  if (!state_.on_ground) {
    return;
  }

  position_ -= options_.up * landing.distance;
  const i32 collider = landing.ground.collider;
  const BodyRecord &body = world_.bodies[world_.colliders[collider].body];
  state_.ground = world_.collider_handle(collider);
  state_.ground_normal = landing.ground.surface_normal;
  state_.ground_velocity = body.type == BodyType::static_body
    ? Vec3{}
    : body.velocity_at(state_.position + landing.ground.point);
}

// Returns false when the character is stuck.
bool CharacterMove::advance(Vec3 movement)
{
  if (is_walking_) {
    movement = horizontal(movement);
  } else if (!is_rising_) {
    movement = without_climbing(movement);
  }

  const f32 floor = height_of(position_);
  Slide slide = slide_to(position_ + movement, floor);
  const bool may_climb = is_walking_ && slide.wall_count > 0 && options_.step_height > 0;
  if (may_climb) {
    const auto progress_of = [&](const Slide &candidate) {
      return dot(candidate.position - position_, movement);
    };
    const std::optional<Slide> stair = climb_stair(movement);
    const bool is_blocked = !slide.fits || progress_of(slide) < 0.999f * length_squared(movement);
    if (stair && is_blocked && progress_of(*stair) > progress_of(slide) + 1e-4f * length_squared(movement)) {
      slide = *stair;
    }
  }
  last_slide_ = slide;
  state_.hit_ceiling |= slide.hit_ceiling;
  // What moved into the character pushes it out, over several moves if necessary.
  if (!slide.fits && !is_overlapping(position_)) {
    return false;
  }

  const f32 rise = height_of(slide.position) - floor;
  position_ = slide.position;
  if (!is_rising_) {
    constexpr f32 landing_distance = 0.005f;
    follow_ground(is_walking_ ? options_.ground_snap + std::max(rise, 0.0f) : landing_distance);
  }
  return true;
}

// Takes the velocity that the surroundings stopped away.
void CharacterMove::finish()
{
  Vec3 velocity = state_.velocity;
  if (state_.on_ground) {
    velocity = horizontal(velocity) + options_.up * height_of(state_.ground_velocity);
  }
  // Twice, because leaving one wall may lead into another.
  for (i32 pass = 0; pass < 2; pass++) {
    for (i32 i = 0; i < last_slide_.wall_count; i++) {
      const Vec3 wall = last_slide_.walls[i];
      velocity -= wall * std::min(dot(velocity, wall), 0.0f);
    }
  }
  for (i32 i = 0; i < last_slide_.wall_count; i++) {
    const Vec3 sideways = horizontal(last_slide_.walls[i]);
    if (length_squared(sideways) > 0.25f) {
      state_.wall_normal = normalize(sideways);
      break;
    }
  }
  state_.velocity = velocity;
  state_.position += position_;
}

CharacterState CharacterMove::run(f32 seconds)
{
  // Slower than this the ground holds on to the character, which carries it over bumps.
  constexpr f32 takeoff_speed = 0.1f;
  const Vec3 movement = state_.velocity * seconds;
  const f32 distance = length(movement);
  const f32 upward_speed = height_of(state_.velocity - (state_.on_ground ? state_.ground_velocity : Vec3{}));
  is_rising_ = upward_speed > takeoff_speed;
  is_walking_ = state_.on_ground && !is_rising_;
  state_.on_ground = false;
  state_.hit_ceiling = false;
  state_.wall_normal = {};
  state_.ground_normal = {};
  state_.ground_velocity = {};
  state_.ground = {};

  const i32 step_count = std::max(1, i32(std::ceil(distance / longest_step())));
  const f32 step_length = distance / f32(step_count);
  gather_around({}, std::min(distance, 8 * longest_step()));
  for (i32 step = 0; step < step_count; step++) {
    const Vec3 up = options_.up;
    Aabb needed{position_, position_};
    needed.add(position_ + up * (options_.height + (is_walking_ ? options_.step_height : 0.0f)));
    needed.add(position_ - up * (is_walking_ ? options_.ground_snap : 0.0f));
    if (!surroundings_.covers(needed.expanded(step_length + widest_detour(step_length)))) {
      gather_around(position_, 8 * longest_step());
    }
    if (!advance(movement / f32(step_count))) {
      // Nothing holds a character that doesn't fit anywhere, but it must not fall through the ground either.
      last_slide_.wall_count = 0;
      state_.velocity = {};
      break;
    }
  }
  finish();
  return state_;
}

void check_options(const CharacterOptions &options)
{
  detail::require(options.radius > 0 && std::isfinite(options.radius), "a character needs a positive radius");
  detail::require(
    options.height >= 2 * options.radius && std::isfinite(options.height),
    "a character must be at least as tall as it is wide");
  detail::require(options.step_height >= 0 && options.ground_snap >= 0, "a character has negative abilities");
  detail::require(std::fabs(length(options.up) - 1) < 0.001f, "the up direction of a character must be a unit vector");
}

CharacterState move(const WorldImpl &world, const CharacterOptions &options, const CharacterState &state, f32 seconds)
{
  detail::require(
    is_finite(state.position) && is_finite(state.velocity),
    "the position and velocity of a character must be finite");
  return CharacterMove(world, options, state).run(seconds);
}

} // namespace

CharacterState World::move_character(const CharacterOptions &options, const CharacterState &state, f32 seconds) const
{
  check_options(options);
  return move(*impl_, options, state, seconds);
}

void World::move_characters(const CharacterOptions &options, std::span<CharacterState> states, f32 seconds)
{
  check_options(options);
  impl_->require_idle();
  impl_->jobs.parallel_for(i32(states.size()), 8, [&](i32 begin, i32 end) {
    for (i32 i = begin; i < end; i++) {
      CharacterState &state = states[std::size_t(i)];
      state = move(*impl_, options, state, seconds);
    }
  });
}

} // namespace tumble
