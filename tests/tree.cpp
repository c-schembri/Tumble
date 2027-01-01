#include "core/tree.hpp"
#include "support.hpp"

using namespace support;

static Aabb random_box(Random &random)
{
  const Vec3 center{random.between(-50, 50), random.between(-50, 50), random.between(-50, 50)};
  const Vec3 half_extents{random.between(0.1f, 2), random.between(0.1f, 2), random.between(0.1f, 2)};
  return {center - half_extents, center + half_extents};
}

TEST_CASE("The tree finds every box after any order of operations")
{
  struct Entry {
    i32 leaf;
    Aabb box;
  };

  const Aabb limits{Vec3::splat(-60), Vec3::splat(60)};
  Random random;
  JobPool jobs(3);
  Tree tree;
  Array<Entry> entries;
  for (i32 round = 0; round < 6000; round++) {
    const f32 choice = random.unit();
    if (choice < 0.5f || entries.empty()) {
      const Aabb box = random_box(random);
      entries.push_back({tree.insert(box, i32(entries.size())), box});
    } else if (choice < 0.8f) {
      Entry &entry = entries[random.index(entries.size())];
      entry.box.add(random_box(random));
      entry.box = {max(entry.box.lo, limits.lo), min(entry.box.hi, limits.hi)};
      tree.enlarge(entry.leaf, entry.box);
    } else if (choice < 0.85f) {
      tree.rebuild(jobs);
      tree.expect_queries(1 << 20);
    } else {
      tree.remove(entries.back().leaf);
      entries.pop_back();
    }
    if (round % 200 == 100) {
      tree.expect_queries(1 << 20);
    }
    if (round % 100 > 5) {
      continue;
    }

    tree.validate();
    const Aabb query = random_box(random);
    i32 found_count = 0;
    tree.query(query, [&](i32) {
      found_count++;
      return true;
    });
    i32 expected_count = 0;
    for (const Entry &entry : entries) {
      expected_count += entry.box.overlaps(query);
    }
    CHECK(found_count == expected_count);
  }
}
