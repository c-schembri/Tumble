#include "geometry/extents.hpp"
#include "world/checks.hpp"
#include "world/world_impl.hpp"

namespace tumble {

bool Collider::is_valid() const
{
  return world_ && is_current(world_->colliders, index_, generation_);
}

Body Collider::body() const
{
  return world_->body_handle(WorldImpl::record_of(*this).body);
}

const Shape &Collider::shape() const
{
  return WorldImpl::record_of(*this).shape;
}

void Collider::set_shape(const Shape &shape)
{
  ColliderRecord &collider = WorldImpl::record_of(*this);
  world_->refresh_contacts_of(i32(index_));
  collider.shape = shape;
  collider.thickness = thickness_of(shape);
  world_->update_mass(collider.body);
  world_->renew_in_tree(i32(index_));
}

Transform Collider::local_transform() const
{
  return WorldImpl::record_of(*this).local_pose;
}

void Collider::set_local_transform(const Transform &pose)
{
  ColliderRecord &collider = WorldImpl::record_of(*this);
  detail::require(is_finite_pose(pose), "the local pose of a collider must be finite");
  world_->refresh_contacts_of(i32(index_));
  collider.local_pose = {pose.position, normalize(pose.rotation)};
  world_->update_mass(collider.body);
  world_->renew_in_tree(i32(index_));
}

Transform Collider::world_transform() const
{
  return world_->world_pose_of(WorldImpl::record_of(*this));
}

Aabb Collider::bounds() const
{
  const ColliderRecord &collider = WorldImpl::record_of(*this);
  return collider.shape.bounds(world_->world_pose_of(collider));
}

const Material &Collider::material() const
{
  return WorldImpl::record_of(*this).material;
}

void Collider::set_material(const Material &material)
{
  ColliderRecord &collider = WorldImpl::record_of(*this);
  world_->require_idle();
  detail::require(is_usable(material), "material values must be finite and not negative");
  const bool changes_mass = material.density != collider.material.density;
  collider.material = material;
  world_->for_each_contact_of(collider.body, [&](i32 index, i32) {
    ContactRecord &contact = world_->contacts[index];
    const ColliderRecord &a = world_->colliders[contact.collider_a];
    const ColliderRecord &b = world_->colliders[contact.collider_b];
    contact.combine_materials(a.material, b.material);
  });
  if (changes_mass) {
    world_->update_mass(collider.body);
  }
  world_->wake(collider.body);
}

CollisionFilter Collider::filter() const
{
  return WorldImpl::record_of(*this).filter;
}

void Collider::set_filter(CollisionFilter filter)
{
  WorldImpl::record_of(*this).filter = filter;
  world_->refresh_contacts_of(i32(index_));
}

bool Collider::is_trigger() const
{
  return WorldImpl::record_of(*this).trigger;
}

void Collider::set_trigger(bool enabled)
{
  ColliderRecord &collider = WorldImpl::record_of(*this);
  if (collider.trigger == enabled) {
    return;
  }
  world_->refresh_contacts_of(i32(index_));
  collider.trigger = enabled;
  world_->update_mass(collider.body);
}

bool Collider::is_queryable() const
{
  return WorldImpl::record_of(*this).queryable;
}

void Collider::set_queryable(bool enabled)
{
  WorldImpl::record_of(*this).queryable = enabled;
}

UserData Collider::user_data() const
{
  return WorldImpl::record_of(*this).user_data;
}

void Collider::set_user_data(UserData data)
{
  WorldImpl::record_of(*this).user_data = data;
}

bool Collider::contains(Vec3 world_point) const
{
  const ColliderRecord &collider = WorldImpl::record_of(*this);
  return collider.shape.contains(world_point, world_->world_pose_of(collider));
}

std::optional<ShapeHit> Collider::raycast(const Ray &ray) const
{
  const ColliderRecord &collider = WorldImpl::record_of(*this);
  return collider.shape.raycast(ray, world_->world_pose_of(collider));
}

void Collider::destroy()
{
  WorldImpl::record_of(*this);
  world_->remove_collider(i32(index_));
}

} // namespace tumble
