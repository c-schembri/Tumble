#include "world/world_impl.hpp"
#include <atomic>

namespace tumble {
namespace {

// Hands out groups from raw memory. Every group is a whole number of blocks.
template <class Group>
class GroupMemory {
public:
  GroupMemory() = default;

  GroupMemory(Array<SolverBlock> &memory, i32 count, std::size_t group_size)
      : blocks_per_group_(group_size / sizeof(SolverBlock))
  {
    const std::size_t needed = static_cast<std::size_t>(count) * blocks_per_group_;
    if (memory.size() < needed) {
      memory.resize(needed + needed / 2);
    }
    blocks_ = memory.data();
  }

  Group *at(i32 index) const
  {
    return reinterpret_cast<Group *>(blocks_ + static_cast<std::size_t>(index) * blocks_per_group_);
  }

private:
  SolverBlock *blocks_ = nullptr;
  std::size_t blocks_per_group_ = 0;
};

// Where the groups of one color are. Its joints come first, then the contacts with one point, then the others.
struct ColorGroups {
  i32 color = 0;
  // Constraints per group.
  i32 lanes = 8;
  i32 first_joint = 0;
  i32 joint_count = 0;
  i32 first_contact = 0;
  i32 contact_counts[2] = {};

  i32 contact_count() const
  {
    return contact_counts[0] + contact_counts[1];
  }
};

// Solves all constraints of the awake bodies for one step.
class StepSolver {
public:
  StepSolver(WorldImpl &world, const StepContext &context);

  void run();

private:
  void lay_out_groups();
  void lay_out_joints(const Color &color, i32 lanes);
  void prepare();
  void substep();
  void store();

  std::span<const ManifoldRef> manifolds_of(const ColorGroups &color, i32 group) const;
  void prefetch_contacts(const Array<ManifoldRef> &manifolds, i32 next_group, i32 lanes) const;

  // work(group, its manifolds)
  template <class Work>
  void for_each_contact_group(Work &&work);
  // work(first group, count, states of its first body)
  template <class Work>
  void for_body_groups(Work &&work);
  // Visits one color after the other, each in parallel. Both are called as solve(first group, count).
  template <class SolveJoints, class SolveContacts>
  void for_each_color(SolveJoints &&solve_joints, SolveContacts &&solve_contacts);

  WorldImpl &world_;
  const StepContext &context_;
  BodyState *states_ = nullptr;
  i32 body_group_count_ = 0;
  i32 contact_group_count_ = 0;
  ColorGroups colors_[color_count + 1];
  i32 used_color_count_ = 0;
  // The joints of every joint group. Point into the joint order of the solver memory.
  Array<std::span<const i32>> joint_batches_;
  GroupMemory<BodyGroup> body_groups_;
  GroupMemory<ContactGroup> contact_groups_;
  GroupMemory<JointGroup> joint_groups_;
  std::atomic<bool> any_restitution_{false};
};

StepSolver::StepSolver(WorldImpl &world, const StepContext &context) : world_(world), context_(context)
{
  body_group_count_ = (i32(world.awake_bodies.size()) + 7) / 8;
  world.states.resize(static_cast<std::size_t>(body_group_count_) * 8 + 1);
  world.states[0] = {};
  states_ = world.states.data();
  lay_out_groups();

  SolverMemory &memory = world.solver_memory;
  body_groups_ = {memory.bodies, body_group_count_, body_group_size()};
  contact_groups_ = {memory.contacts, contact_group_count_, contact_group_size()};
  joint_groups_ = {memory.joints, i32(joint_batches_.size()), joint_group_size()};
}

void StepSolver::lay_out_groups()
{
  // The batches below point into this array, so it must not grow.
  Array<i32> &joint_order = world_.solver_memory.joint_order;
  joint_order.clear();
  joint_order.reserve(world_.awake_joints.size());
  for (i32 i = 0; i <= color_count; i++) {
    // The overflow color comes first and has one constraint per group, because its constraints may share bodies.
    const i32 color_index = i == 0 ? overflow_color : i - 1;
    const Color &color = world_.colors[color_index];
    if (color.empty()) {
      continue;
    }

    ColorGroups &groups = colors_[used_color_count_++];
    groups.color = color_index;
    groups.lanes = color_index == overflow_color ? 1 : 8;
    groups.first_joint = i32(joint_batches_.size());
    lay_out_joints(color, groups.lanes);
    groups.joint_count = i32(joint_batches_.size()) - groups.first_joint;
    groups.first_contact = contact_group_count_;
    for (i32 kind = 0; kind < 2; kind++) {
      groups.contact_counts[kind] = (i32(color.contacts[kind].size()) + groups.lanes - 1) / groups.lanes;
    }
    contact_group_count_ += groups.contact_count();
  }
}

void StepSolver::lay_out_joints(const Color &color, i32 lanes)
{
  if (color.joints.empty()) {
    return;
  }

  Array<i32> &joint_order = world_.solver_memory.joint_order;
  for (i32 type = 0; type < joint_type_count; type++) {
    const std::size_t begin = joint_order.size();
    for (const i32 joint : color.joints) {
      if (i32(world_.joints[joint].type) == type) {
        joint_order.push_back(joint);
      }
    }
    for (std::size_t i = begin; i < joint_order.size(); i += std::size_t(lanes)) {
      const std::size_t count = std::min(std::size_t(lanes), joint_order.size() - i);
      joint_batches_.push_back({joint_order.data() + i, count});
    }
  }
}

std::span<const ManifoldRef> StepSolver::manifolds_of(const ColorGroups &color, i32 group) const
{
  const i32 local = group - color.first_contact;
  const i32 kind = local < color.contact_counts[0] ? 0 : 1;
  const i32 index = kind == 0 ? local : local - color.contact_counts[0];
  const Array<ManifoldRef> &manifolds = world_.colors[color.color].contacts[kind];
  const i32 first = index * color.lanes;
  const i32 count = std::min(color.lanes, i32(manifolds.size()) - first);
  prefetch_contacts(manifolds, first + color.lanes, color.lanes);
  return {&manifolds[first], static_cast<std::size_t>(count)};
}

void StepSolver::prefetch_contacts(const Array<ManifoldRef> &manifolds, i32 next_group, i32 lanes) const
{
  const i32 count = i32(manifolds.size());
  for (i32 i = next_group + lanes; i < std::min(next_group + 2 * lanes, count); i++) {
    prefetch(&world_.contacts[manifolds[i].contact], sizeof(ContactRecord) / 64);
  }
  for (i32 i = next_group; i < std::min(next_group + lanes, count); i++) {
    const ContactRecord &contact = world_.contacts[manifolds[i].contact];
    prefetch(&world_.bodies[contact.body_a], 2);
    prefetch(&world_.bodies[contact.body_b], 2);
  }
}

template <class Work>
void StepSolver::for_each_contact_group(Work &&work)
{
  world_.jobs.parallel_for(contact_group_count_, 16, [&](i32 begin, i32 end) {
    i32 color = 0;
    for (i32 i = begin; i < end; i++) {
      while (i >= colors_[color].first_contact + colors_[color].contact_count()) {
        color++;
      }
      work(*contact_groups_.at(i), manifolds_of(colors_[color], i));
    }
  });
}

template <class Work>
void StepSolver::for_body_groups(Work &&work)
{
  world_.jobs.parallel_for(body_group_count_, 32, [&](i32 begin, i32 end) {
    work(begin, end - begin, states_ + 1 + begin * 8);
  });
}

template <class SolveJoints, class SolveContacts>
void StepSolver::for_each_color(SolveJoints &&solve_joints, SolveContacts &&solve_contacts)
{
  for (i32 i = 0; i < used_color_count_; i++) {
    const ColorGroups &color = colors_[i];
    const auto solve_range = [&](i32 begin, i32 end) {
      const i32 joint_end = std::min(end, color.joint_count);
      if (joint_end > begin) {
        solve_joints(joint_groups_.at(color.first_joint + begin), joint_end - begin);
      }
      const i32 contact_begin = std::max(begin - color.joint_count, 0);
      const i32 contact_end = end - color.joint_count;
      if (contact_end > contact_begin) {
        solve_contacts(contact_groups_.at(color.first_contact + contact_begin), contact_end - contact_begin);
      }
    };
    const i32 count = color.joint_count + color.contact_count();
    if (color.color == overflow_color) {
      solve_range(0, count);
    } else {
      world_.jobs.parallel_for(count, 24, solve_range);
    }
  }
}

void StepSolver::prepare()
{
  const std::span<const i32> awake_bodies = world_.awake_bodies;
  for_body_groups([&](i32 first, i32 count, BodyState *states) {
    for (i32 i = 0; i < count; i++) {
      const std::size_t begin = static_cast<std::size_t>(first + i) * 8;
      const std::size_t lanes = std::min<std::size_t>(8, awake_bodies.size() - begin);
      const std::span<const i32> bodies = awake_bodies.subspan(begin, lanes);
      prepare_bodies(world_, bodies, *body_groups_.at(first + i), states + i * 8, context_);
    }
  });
  for_each_contact_group([&](ContactGroup &group, std::span<const ManifoldRef> manifolds) {
    if (prepare_contacts(world_, manifolds, group)) {
      any_restitution_.store(true, std::memory_order_relaxed);
    }
  });
  world_.jobs.parallel_for(i32(joint_batches_.size()), 8, [&](i32 begin, i32 end) {
    for (i32 i = begin; i < end; i++) {
      prepare_joints(world_, joint_batches_[i], *joint_groups_.at(i), context_);
    }
  });
}

void StepSolver::substep()
{
  for_body_groups([&](i32 first, i32 count, BodyState *states) {
    integrate_velocities(body_groups_.at(first), count, states);
  });
  for_each_color(
    [&](JointGroup *groups, i32 count) {
      warm_start_joints(groups, count, states_, context_.substep);
    },
    [&](ContactGroup *groups, i32 count) {
      warm_start_contacts(groups, count, states_);
    });

  const auto solve_constraints = [&](SolvePass pass) {
    for_each_color(
      [&](JointGroup *groups, i32 count) {
        solve_joints(groups, count, states_, context_, pass);
      },
      [&](ContactGroup *groups, i32 count) {
        solve_contacts(groups, count, states_, context_, pass);
      });
  };
  solve_constraints(SolvePass::with_bias);
  for_body_groups([&](i32 first, i32 count, BodyState *states) {
    integrate_poses(body_groups_.at(first), count, states, context_.substep);
  });
  solve_constraints(SolvePass::relax);
}

void StepSolver::store()
{
  for_each_contact_group([&](const ContactGroup &group, std::span<const ManifoldRef> manifolds) {
    store_contacts(world_, manifolds, group);
  });
  world_.jobs.parallel_for(i32(joint_batches_.size()), 8, [&](i32 begin, i32 end) {
    finish_joints(joint_groups_.at(begin), end - begin, states_, context_);
  });
}

void StepSolver::run()
{
  prepare();
  for (i32 i = 0; i < world_.options.substeps; i++) {
    substep();
  }
  if (any_restitution_) {
    for_each_color(
      [](JointGroup *, i32) {
      },
      [&](ContactGroup *groups, i32 count) {
        restitute_contacts(groups, count, states_, world_.options.restitution_threshold);
      });
  }
  store();
}

} // namespace

void WorldImpl::solve(const StepContext &context)
{
  StepSolver solver(*this, context);
  solver.run();
}

} // namespace tumble
