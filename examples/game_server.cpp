#include <tumble>
#include <algorithm>
#include <cmath>
#include <cstdio>

// A server simulates players and crates on hilly ground and sends what moved to a client, which copies it.
namespace {

using namespace tumble;

constexpr f32 time_step = 1 / 60.0f;
constexpr Vec3 gravity{0, -9.81f, 0};

// What a network message says about one crate.
struct CrateUpdate {
  u64 crate;
  Motion motion;
};

Result<Shape> make_hills()
{
  constexpr i32 size = 65;
  Array<f32> heights;
  for (i32 z = 0; z < size; z++) {
    for (i32 x = 0; x < size; x++) {
      heights.push_back(std::sin(f32(x) * 0.2f) + std::cos(f32(z) * 0.3f));
    }
  }
  return Shape::height_field({.columns = size, .rows = size, .heights = heights});
}

Array<Body> add_crates(World &world)
{
  Array<Body> crates;
  for (i32 i = 0; i < 100; i++) {
    const Vec3 position{f32(i % 10) * 3 - 15, 4, f32(i) * 0.3f - 15};
    crates.push_back(
      world.create_body({.position = position, .shape = Shape::box({0.4f, 0.4f, 0.4f}), .user_data = i}));
  }
  return crates;
}

// Players are plain values outside of the world, so a client can predict its own with the same code.
void move_players(World &world, Array<CharacterState> &players, Vec3 walk)
{
  for (CharacterState &player : players) {
    const f32 falling = player.on_ground ? 0 : player.velocity.y;
    player.velocity = walk + Vec3{0, falling, 0} + gravity * time_step;
  }
  world.move_characters({.height = 1.9f}, players, time_step);
}

} // namespace

int main()
{
  const Result<Shape> hills = make_hills();
  if (!hills) {
    return report_error(hills);
  }

  World server({.threads = 0});
  server.create_static({.shape = *hills});
  const Array<Body> crates = add_crates(server);
  World client;
  client.create_static({.shape = *hills});
  Array<Body> client_crates = add_crates(client);

  Array<CharacterState> players;
  for (i32 i = 0; i < 20; i++) {
    players.push_back({.position = {-10, 3, f32(i) - 10}});
  }

  std::size_t update_count = 0;
  for (i32 i = 0; i < 600; i++) {
    server.step(time_step);
    move_players(server, players, {2, 0, 0});

    // Crates at rest cost nothing.
    Array<CrateUpdate> message;
    for (const Body &body : server.events().bodies_moved) {
      message.push_back({body.user_data().id(), body.motion()});
    }
    update_count += message.size();

    for (const CrateUpdate &update : message) {
      client_crates[update.crate].set_motion(update.motion);
    }
  }

  const auto standing = std::count_if(players.begin(), players.end(), [](const CharacterState &player) {
    return player.on_ground;
  });
  std::printf("%d of %d players stand on the ground\n", i32(standing), i32(players.size()));
  std::printf("sent %d updates instead of %d\n", i32(update_count), 600 * i32(crates.size()));
  std::printf("crate 7 is %.3f m off on the client\n", distance(crates[7].position(), client_crates[7].position()));
  return 0;
}
