#include "world/world_impl.hpp"
#include <chrono>

namespace tumble {
namespace {

class Stopwatch {
public:
  // Milliseconds since the last call.
  f32 lap()
  {
    const Clock::time_point now = Clock::now();
    const f32 elapsed = Milliseconds(now - lap_start_).count();
    lap_start_ = now;
    return elapsed;
  }

  f32 total() const
  {
    return Milliseconds(Clock::now() - start_).count();
  }

private:
  using Clock = std::chrono::steady_clock;
  using Milliseconds = std::chrono::duration<f32, std::milli>;

  Clock::time_point start_ = Clock::now();
  Clock::time_point lap_start_ = start_;
};

StepContext make_context(const WorldOptions &options, f32 seconds)
{
  const f32 substep = seconds / f32(options.substeps);
  const f32 inv_substep = 1 / substep;
  // Stiffer contacts than this resonate with the solver in large pyramids.
  const f32 contact_frequency = std::min(options.contact_frequency, 0.2f * inv_substep);
  const f32 joint_frequency = std::min(options.joint_frequency, 0.25f * inv_substep);

  StepContext context;
  context.substep = substep;
  context.inv_substep = inv_substep;
  context.contact_softness = Softness::spring(contact_frequency, options.contact_damping, substep);
  context.joint_softness = Softness::spring(joint_frequency, options.joint_damping, substep);
  context.max_push_speed = options.max_push_speed;
  return context;
}

template <class Record>
i32 count_used(const Array<Record> &records, const Array<i32> &free_list)
{
  return i32(records.size() - free_list.size());
}

} // namespace

// Work that runs in parallel writes only to its own element, and everything that depends on an order runs serially in
// index order, so the results don't depend on the number of threads.
void WorldImpl::step(f32 seconds)
{
  detail::require(!stepping, "step() was called from inside step()");
  detail::require(seconds >= 0 && std::isfinite(seconds), "a step must take a finite time that is not negative");

  bodies_moved.clear();
  bodies_fell_asleep.clear();
  contacts_began.clear();
  contacts_ended.clear();
  hits.clear();
  triggers_entered.clear();
  triggers_exited.clear();
  std::swap(contacts_ended, pending_contacts_ended);
  std::swap(triggers_exited, pending_triggers_exited);
  stats = {};

  if (seconds > 0) {
    stepping = true;
    Stopwatch stopwatch;
    find_pairs();
    stats.broad_phase = stopwatch.lap();
    update_contacts();
    stats.narrow_phase = stopwatch.lap();
    update_graph();
    stats.contact_update = stopwatch.lap();
    solve(make_context(options, seconds));
    stats.solve = stopwatch.lap();
    finish_bodies(seconds);
    stats.finish = stopwatch.lap();
    for (const i32 body : awake_bodies) {
      bodies_moved.push_back(body_handle(body));
    }
    report_contacts();
    update_sleep();
    stats.sleep = stopwatch.lap();
    stats.total = stopwatch.total();

    stats.bodies = count_used(bodies, free_bodies);
    stats.awake_bodies = i32(awake_bodies.size());
    stats.colliders = count_used(colliders, free_colliders);
    stats.joints = count_used(joints, free_joints);
    stats.contacts = count_used(contacts, free_contacts);
    stats.threads = jobs.thread_count();
    for (const Color &color : colors) {
      stats.touching_contacts += i32(color.contacts[0].size() + color.contacts[1].size());
      stats.colors += color.empty() ? 0 : 1;
    }
    step_index++;
    stepping = false;
  }
  events = {bodies_moved, bodies_fell_asleep, contacts_began, contacts_ended, hits, triggers_entered, triggers_exited};
}

} // namespace tumble
