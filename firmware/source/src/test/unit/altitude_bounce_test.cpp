#include "flight/altitude_bounce.h"

#include <cassert>
#include <cmath>
#include <cstdint>

using State = AltitudeWaypoints::State;
using Point = AltitudeWaypoints::Point;

int main()
{
  float target = 0.0f;
  float rate = 0.0f;
  const Point sequence[] = {{150, 3000}, {-100, 3000}, {200, 4000}};
  AltitudeWaypoints profile;
  const uint32_t start = UINT32_MAX - 20;
  assert(!profile.lease(0, start, sequence, 3));
  assert(!profile.lease(42, start, nullptr, 0));
  assert(profile.lease(42, start, sequence, 3));
  assert(!profile.lease(43, start, sequence, 3));

  float measured = 60.0f;
  for (uint32_t elapsed = 0; elapsed <= 10000; elapsed += 10) {
    const uint32_t now = start + elapsed;
    if (elapsed % 40 == 0) {
      assert(profile.lease(42, now, nullptr, 0));
    }
    assert(profile.update(now, true, true, measured, 0.0f, 120.0f, target, rate));
    measured = target;
    assert(target >= 50.0f && target <= 80.0f);
    assert(std::fabs(rate) <= 15.0f);
    if (elapsed == 1500) {
      assert(std::fabs(target - 67.5f) < 0.01f && profile.reached() == 0);
    } else if (elapsed == 3000) {
      assert(target == 75.0f && profile.reached() == 1 && rate == 0.0f);
    } else if (elapsed == 6000) {
      assert(target == 50.0f && profile.reached() == 2 && rate == 0.0f);
    }
  }
  assert(profile.state() == State::Complete && profile.reached() == 3);
  assert(target == 80.0f && rate == 0.0f && profile.offsetMm() == 200);
  assert(profile.lease(42, 10100, sequence, 3));
  assert(!profile.update(10100, true, true, measured, 0.0f, 120.0f, target, rate));

  const Point tooFast = {300, 500};
  const Point tooHigh = {301, 5000};
  AltitudeWaypoints constraints;
  assert(!constraints.lease(1, 0, &tooFast, 1));
  assert(!constraints.lease(1, 0, &tooHigh, 1));
  assert(constraints.lease(1, 0, sequence, 3));
  assert(!constraints.update(0, true, true, 60.0f, 0.0f, 75.0f, target, rate));
  assert(constraints.state() == State::Rejected);
  assert(!constraints.lease(1, 20, sequence, 3));

  AltitudeWaypoints expiry;
  assert(expiry.lease(1, 0, sequence, 3));
  assert(expiry.update(0, true, true, 55.0f, 0.0f, 120.0f, target, rate));
  assert(!expiry.lease(1, AltitudeWaypoints::MaxUpdateGapMs, nullptr, 0));
  assert(expiry.state() == State::Expired);

  AltitudeWaypoints lostLink;
  assert(lostLink.lease(1, 0, sequence, 3));
  assert(lostLink.update(0, true, true, 55.0f, 0.0f, 120.0f, target, rate));
  assert(lostLink.update(100, true, true, 55.0f, 0.0f, 120.0f, target, rate));
  assert(lostLink.update(200, true, true, 55.0f, 0.0f, 120.0f, target, rate));
  assert(!lostLink.update(300, true, true, 55.0f, 0.0f, 120.0f, target, rate));
  assert(lostLink.state() == State::Expired);
  assert(!lostLink.lease(1, 310, sequence, 3));

  AltitudeWaypoints unreached;
  assert(unreached.lease(1, 0, sequence, 3));
  for (uint32_t now = 0; now < 5000; now += 20) {
    assert(unreached.lease(1, now, nullptr, 0));
    assert(unreached.update(now, true, true, 60.0f, 0.0f, 120.0f, target, rate));
    assert(unreached.reached() == 0);
  }
  assert(!unreached.update(5000, true, true, 60.0f, 0.0f, 120.0f, target, rate));
  assert(unreached.state() == State::Unreached && unreached.reached() == 0);
  assert(unreached.lease(2, 5010, sequence, 3));
  unreached.cancel();
  assert(unreached.state() == State::Cancelled && !unreached.lease(2, 5020, sequence, 3));
}
