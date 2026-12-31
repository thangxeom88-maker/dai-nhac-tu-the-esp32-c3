// Run on a desktop with C++17. No board or Arduino libraries required.
#define HOST_TEST
#include "../nhac_tu_the/nhac_tu_the.ino"
#include <cassert>
#include <cstdio>

int main() {
  Channel c;
  c.enabled = true;
  Coach coach;
  coach.delayS = 3; // default loaded from preferences at startup
  auto tick = [&](int count, float degrees, bool fast = false) {
    for (int i = 0; i < count; ++i) coach.step(0.125f, c, degrees, fast);
  };
  tick(32, 8);
  tick(32, 9, true);
  assert(!coach.cue);
  tick(23, 9);
  assert(!coach.cue);
  tick(1, 9);
  assert(coach.cue && coach.motorOn() && coach.cues == 1);
  tick(5, 6);
  assert(coach.beepOn() && !coach.motorOn());
  tick(1, 4);
  assert(coach.cue);
  tick(1, 3);
  assert(!coach.cue && coach.fixed == 1);
  tick(24 + 64, 12);
  assert(!coach.cue && coach.missed == 1 && coach.restT > 0);
  tick(32, 12);
  assert(!coach.cue);
  ChoDeo worn;
  for (int i = 0; i < 23; ++i) assert(!worn.step(0.125f, true));
  assert(worn.step(0.125f, true));
  KhanCap alarm;
  assert(!alarm.step(1.5f, 50));
  assert(!alarm.step(1, 51));
  assert(alarm.step(0.5f, 51));
  puts("OK");
}
