// ─────────────────────────────────────────────
// PinTracker
// Selects tag or anchor role at startup.
// ─────────────────────────────────────────────

#include <Arduino.h>

#include "PinTracker_shared.h"
#include "PinTracker_tag_role.h"
#include "PinTracker_anchor_role.h"

enum PinTrackerRole
{
  PINTRACKER_ROLE_TAG,
  PINTRACKER_ROLE_ANCHOR
};

PinTrackerRole pintracker_role = PINTRACKER_ROLE_TAG;

PinTrackerRole detectPinTrackerRole()
{
  pinMode(PIN_ID0, INPUT_PULLDOWN);
  pinMode(PIN_ID1, INPUT_PULLDOWN);

  delay(5);

  bool id0 = digitalRead(PIN_ID0);
  bool id1 = digitalRead(PIN_ID1);

  return (id0 || id1) ? PINTRACKER_ROLE_ANCHOR : PINTRACKER_ROLE_TAG;
}

void setup()
{
  pintracker_role = detectPinTrackerRole();

  if (pintracker_role == PINTRACKER_ROLE_ANCHOR)
    setup_anchor();
  else
    setup_tag();
}

void loop()
{
  if (pintracker_role == PINTRACKER_ROLE_ANCHOR)
    loop_anchor();
  else
    loop_tag();
}
