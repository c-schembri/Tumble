#include "world/checks.hpp"
#include "world/world_impl.hpp"

namespace tumble {
namespace {

i32 resolve_thread_count(i32 threads)
{
  return threads > 0 ? threads : i32(std::max(1u, std::thread::hardware_concurrency()));
}

i32 clamp_substeps(i32 count)
{
  return std::clamp(count, 1, 64);
}

// Handles carry a mutable pointer: that a query is const does not extend to the objects it finds.
WorldImpl *mutable_pointer(const WorldImpl *world)
{
  return const_cast<WorldImpl *>(world);
}

} // namespace

WorldImpl::WorldImpl(const WorldOptions &world_options)
    : options(world_options), jobs(resolve_thread_count(world_options.threads))
{
  options.substeps = clamp_substeps(world_options.substeps);
}

Body WorldImpl::body_handle(i32 body) const
{
  return {mutable_pointer(this), u32(body), bodies[body].generation};
}

Collider WorldImpl::collider_handle(i32 collider) const
{
  return {mutable_pointer(this), u32(collider), colliders[collider].generation};
}

Joint WorldImpl::joint_handle(i32 joint) const
{
  return {mutable_pointer(this), u32(joint), joints[joint].generation};
}

i32 WorldImpl::index_of(const Body &body) const
{
  detail::require(body.is_valid(), "an empty or destroyed Body handle was used");
  detail::require(body.world_ == this, "a Body belongs to another world");
  return i32(body.index_);
}

BodyRecord &WorldImpl::record_of(const Body &body)
{
  detail::require(body.is_valid(), "an empty or destroyed Body handle was used");
  return body.world_->bodies[body.index_];
}

ColliderRecord &WorldImpl::record_of(const Collider &collider)
{
  detail::require(collider.is_valid(), "an empty or destroyed Collider handle was used");
  return collider.world_->colliders[collider.index_];
}

JointRecord &WorldImpl::record_of(const Joint &joint)
{
  detail::require(joint.is_valid(), "an empty or destroyed Joint handle was used");
  return joint.world_->joints[joint.index_];
}

void WorldImpl::require_idle() const
{
  detail::require(!stepping, "a world cannot be modified during step()");
}

void WorldImpl::wake_all()
{
  for (std::size_t i = 0; i < bodies.size(); i++) {
    if (bodies[i].alive) {
      wake(i32(i));
    }
  }
}

World::World(const WorldOptions &options) : impl_(std::make_unique<WorldImpl>(options))
{
}

World::~World() = default;
World::World(World &&) noexcept = default;
World &World::operator=(World &&) noexcept = default;

Body World::create_body(const BodyOptions &options)
{
  return impl_->body_handle(impl_->create_body(options));
}

Body World::create_body(const BodyOptions &options, const ColliderOptions &collider)
{
  const i32 body = impl_->create_body(options);
  impl_->add_collider(body, collider);
  return impl_->body_handle(body);
}

Body World::create_body(const BodyOptions &options, std::initializer_list<ColliderOptions> colliders)
{
  const i32 body = impl_->create_body(options);
  for (const ColliderOptions &collider : colliders) {
    impl_->add_collider(body, collider);
  }
  // Every collider moved the centre of mass, but the options give the velocity of the final one.
  if (options.type != BodyType::static_body) {
    BodyRecord &record = impl_->bodies[body];
    record.linear_velocity = options.linear_velocity;
    record.stop_locked_axes();
  }
  return impl_->body_handle(body);
}

Body World::create_static(const ColliderOptions &collider, const Transform &pose)
{
  BodyOptions options;
  options.type = BodyType::static_body;
  options.position = pose.position;
  options.rotation = pose.rotation;
  return create_body(options, collider);
}

Joint World::create_joint(const FixedJointOptions &options)
{
  JointRecord joint;
  joint.type = JointType::fixed;
  joint.collide_connected = options.collide_connected;
  const Vec3 axis{1, 0, 0};
  return impl_->joint_handle(impl_->create_joint(joint, options.a, options.b, options.anchor, options.anchor, axis));
}

Joint World::create_joint(const BallJointOptions &options)
{
  JointRecord joint;
  joint.type = JointType::ball;
  joint.collide_connected = options.collide_connected;
  joint.cone_limit = options.cone_limit;
  joint.twist_limit = options.twist_limit;
  return impl_->joint_handle(
    impl_->create_joint(joint, options.a, options.b, options.anchor, options.anchor, options.axis));
}

Joint World::create_joint(const HingeJointOptions &options)
{
  JointRecord joint;
  joint.type = JointType::hinge;
  joint.collide_connected = options.collide_connected;
  joint.limits = options.limits;
  joint.motor = options.motor;
  joint.spring = options.spring;
  return impl_->joint_handle(
    impl_->create_joint(joint, options.a, options.b, options.anchor, options.anchor, options.axis));
}

Joint World::create_joint(const SliderJointOptions &options)
{
  JointRecord joint;
  joint.type = JointType::slider;
  joint.collide_connected = options.collide_connected;
  joint.limits = options.limits;
  joint.motor = options.motor;
  joint.spring = options.spring;
  return impl_->joint_handle(
    impl_->create_joint(joint, options.a, options.b, options.anchor, options.anchor, options.axis));
}

Joint World::create_joint(const DistanceJointOptions &options)
{
  JointRecord joint;
  joint.type = JointType::distance;
  joint.collide_connected = options.collide_connected;
  joint.limits = options.limits;
  joint.spring = options.spring;
  if (!joint.limits && !joint.spring) {
    const f32 rod_length = length(options.anchor_b - options.anchor_a);
    joint.limits = Range{rod_length, rod_length};
  }
  const Vec3 axis{1, 0, 0};
  return impl_->joint_handle(
    impl_->create_joint(joint, options.a, options.b, options.anchor_a, options.anchor_b, axis));
}

void World::step(f32 seconds)
{
  impl_->step(seconds);
}

const Events &World::events() const
{
  return impl_->events;
}

const StepStats &World::stats() const
{
  return impl_->stats;
}

Vec3 World::gravity() const
{
  return impl_->options.gravity;
}

void World::set_gravity(Vec3 gravity)
{
  detail::require(is_finite(gravity), "gravity must be finite");
  impl_->require_idle();
  impl_->options.gravity = gravity;
  impl_->wake_all();
}

void World::set_substeps(i32 count)
{
  impl_->require_idle();
  impl_->options.substeps = clamp_substeps(count);
}

void World::set_sleeping(bool enabled)
{
  impl_->require_idle();
  impl_->options.sleeping = enabled;
  if (!enabled) {
    impl_->wake_all();
  }
}

void World::set_continuous(bool enabled)
{
  impl_->require_idle();
  impl_->options.continuous = enabled;
}

void World::set_pair_filter(detail::Function<bool(const Collider &, const Collider &)> filter)
{
  impl_->require_idle();
  impl_->pair_filter = std::move(filter);
}

Array<Body> World::bodies() const
{
  Array<Body> result;
  for (std::size_t i = 0; i < impl_->bodies.size(); i++) {
    if (impl_->bodies[i].alive) {
      result.push_back(impl_->body_handle(i32(i)));
    }
  }
  return result;
}

Array<Joint> World::joints() const
{
  Array<Joint> result;
  for (std::size_t i = 0; i < impl_->joints.size(); i++) {
    if (impl_->joints[i].alive) {
      result.push_back(impl_->joint_handle(i32(i)));
    }
  }
  return result;
}

} // namespace tumble
