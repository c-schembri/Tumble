#include "world/world_impl.hpp"

namespace tumble {

void WorldImpl::add_awake(i32 index)
{
  BodyRecord &body = bodies[index];
  const bool is_awake = body.state != 0;
  if (is_awake || body.type == BodyType::static_body || !body.enabled) {
    return;
  }

  awake_bodies.push_back(index);
  body.state = i32(awake_bodies.size());
  body.sleep_time = 0;
  for_each_contact_of(index, [&](i32 contact, i32) {
    wake_contact(contact);
  });
  for_each_joint_of(index, [&](i32 joint, i32 other) {
    if (other < 0 || bodies[other].enabled) {
      add_joint_to_graph(joint);
    }
  });
}

void WorldImpl::remove_awake(i32 index)
{
  BodyRecord &body = bodies[index];
  const bool is_awake = body.state != 0;
  if (!is_awake) {
    return;
  }

  const i32 last = awake_bodies.back();
  awake_bodies[body.state - 1] = last;
  bodies[last].state = body.state;
  awake_bodies.pop_back();
  body.state = 0;
}

void WorldImpl::wake(i32 index)
{
  BodyRecord &body = bodies[index];
  if (!body.enabled || body.type == BodyType::static_body) {
    return;
  }
  body.sleep_time = 0;
  const bool is_awake = body.state != 0;
  if (is_awake) {
    return;
  }

  Array<i32> stack{index};
  const auto push = [&](i32 other) {
    if (other >= 0 && bodies[other].is_dynamic() && !bodies[other].state && bodies[other].enabled) {
      stack.push_back(other);
    }
  };
  while (!stack.empty()) {
    const i32 current = stack.back();
    stack.pop_back();
    if (bodies[current].state) {
      continue;
    }

    add_awake(current);
    for_each_contact_of(current, [&](i32 contact, i32 other) {
      if (!contacts[contact].sensor && contacts[contact].has_points()) {
        push(other);
      }
    });
    for_each_joint_of(current, [&](i32, i32 other) {
      push(other);
    });
  }
}

void WorldImpl::wake_both(const BodyPair &pair)
{
  wake(pair.body_a);
  if (pair.body_b >= 0) {
    wake(pair.body_b);
  }
}

void WorldImpl::sleep_bodies(std::span<const i32> sleepers)
{
  for (const i32 index : sleepers) {
    BodyRecord &body = bodies[index];
    body.linear_velocity = {};
    body.angular_velocity = {};
    body.force = {};
    body.torque = {};
    remove_awake(index);
  }

  const auto is_awake = [&](i32 body) {
    return body >= 0 && bodies[body].state != 0;
  };
  for (const i32 index : sleepers) {
    for_each_contact_of(index, [&](i32 contact, i32 other) {
      if (!is_awake(other)) {
        sleep_contact(contact);
      }
    });
    for_each_joint_of(index, [&](i32 joint, i32 other) {
      if (!is_awake(other)) {
        remove_joint_from_graph(joint);
      }
    });
  }
}

void WorldImpl::sleep_island(i32 body)
{
  Array<i32> island{body};
  Array<u8> visited(bodies.size(), 0);
  visited[body] = 1;
  const auto push = [&](i32 other) {
    if (other >= 0 && !visited[other] && bodies[other].is_dynamic()) {
      visited[other] = 1;
      island.push_back(other);
    }
  };
  // The island grows while it is walked.
  for (std::size_t i = 0; i < island.size(); i++) {
    const i32 current = island[i];
    for_each_contact_of(current, [&](i32 contact, i32 other) {
      if (!contacts[contact].sensor && contacts[contact].has_points()) {
        push(other);
      }
    });
    for_each_joint_of(current, [&](i32, i32 other) {
      push(other);
    });
  }
  sleep_bodies(island);
}

namespace {

// Joins awake bodies that touch or are connected. Every island sleeps as long as its most restless body.
class Islands {
public:
  explicit Islands(const WorldImpl &world) : world_(world)
  {
    const i32 count = i32(world.awake_bodies.size()) + 1;
    parents_.resize(static_cast<std::size_t>(count));
    sleep_times_.resize(static_cast<std::size_t>(count));
    for (i32 state = 0; state < count; state++) {
      parents_[state] = state;
    }
    for (i32 state = 1; state < count; state++) {
      sleep_times_[state] = world.bodies[world.awake_bodies[state - 1]].sleep_time;
    }
  }

  void join(const BodyPair &pair)
  {
    if (pair.body_b < 0) {
      return;
    }

    const BodyRecord &a = world_.bodies[pair.body_a];
    const BodyRecord &b = world_.bodies[pair.body_b];
    if (a.is_dynamic() && b.is_dynamic()) {
      const i32 root_a = root_of(a.state);
      const i32 root_b = root_of(b.state);
      parents_[std::max(root_a, root_b)] = std::min(root_a, root_b);
      return;
    }

    // A moving kinematic body keeps what it touches awake.
    const BodyRecord &other = a.is_dynamic() ? b : a;
    const BodyRecord &dynamic = a.is_dynamic() ? a : b;
    const bool is_moving = !(other.linear_velocity == Vec3{}) || !(other.angular_velocity == Vec3{});
    if (other.type == BodyType::kinematic_body && is_moving) {
      sleep_times_[dynamic.state] = 0;
    }
  }

  Array<i32> bodies_asleep_for(f32 seconds)
  {
    const i32 count = i32(parents_.size());
    for (i32 state = 1; state < count; state++) {
      f32 &island_time = sleep_times_[root_of(state)];
      island_time = std::min(island_time, sleep_times_[state]);
    }

    Array<i32> sleepers;
    for (i32 state = 1; state < count; state++) {
      if (sleep_times_[root_of(state)] >= seconds) {
        sleepers.push_back(world_.awake_bodies[state - 1]);
      }
    }
    return sleepers;
  }

private:
  i32 root_of(i32 state)
  {
    while (parents_[state] != state) {
      parents_[state] = parents_[parents_[state]];
      state = parents_[state];
    }
    return state;
  }

  const WorldImpl &world_;
  // Both are indexed like the states of the world.
  Array<i32> parents_;
  Array<f32> sleep_times_;
};

} // namespace

void WorldImpl::update_sleep()
{
  constexpr u64 steps_between_checks = 8;
  if (!options.sleeping || step_index % steps_between_checks != 0) {
    return;
  }

  // Looking for islands is worthwhile only when some body has been still for long enough.
  const bool has_candidate = std::any_of(awake_bodies.begin(), awake_bodies.end(), [&](i32 body) {
    return bodies[body].sleep_time >= options.sleep_delay;
  });
  if (!has_candidate) {
    return;
  }

  Islands islands(*this);
  for (const Color &color : colors) {
    for (const Array<ManifoldRef> &members : color.contacts) {
      for (const ManifoldRef &member : members) {
        islands.join(contacts[member.contact]);
      }
    }
    for (const i32 joint : color.joints) {
      islands.join(joints[joint]);
    }
  }
  const Array<i32> sleepers = islands.bodies_asleep_for(options.sleep_delay);
  sleep_bodies(sleepers);
  for (const i32 body : sleepers) {
    bodies_fell_asleep.push_back(body_handle(body));
  }
}

} // namespace tumble
