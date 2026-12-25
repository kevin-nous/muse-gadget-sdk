# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""main/adv_pace.h, the advertising pace: staged intervals, duty cycle, flap damping.

Set up: fast 30-50 ms for 30 s, 417.5 ms, 1 s at 15 min disconnected,
duty-cycled (10 s on at 1 s, 50 s off) at 60 min. Unpaired: fast 5 min,
1 s, duty-cycled at 30 min. More than 3 disconnects (or talk presses)
in 10 min suppresses the fast window.
"""

from __future__ import annotations

import os
import shlex
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "adv_pace.h"

#define S 1000000LL
#define MIN (60LL * S)
static const adv_pace_mode_t PAIRED = ADV_PACE_MODE_PAIRED;
static const adv_pace_mode_t UNPAIRED = ADV_PACE_MODE_UNPAIRED;

static adv_pace_stage_t stage(const adv_pace_t *a, int64_t now, adv_pace_mode_t mode) {
    return adv_pace_stage(a, now, mode);
}

static void itvl(const adv_pace_t *a, int64_t now, adv_pace_mode_t mode, bool companion,
                 uint16_t want_min, uint16_t want_max) {
    uint16_t min = 0xffff, max = 0xffff;
    adv_pace_itvl(a, now, mode, companion, &min, &max);
    assert(min == want_min && max == want_max);
}

int main(void) {
    /* Set up, from boot: fast 30 s, 417.5 ms, 1 s at 15 min, duty at 60. */
    adv_pace_t a = {0};
    int64_t t0 = 100 * S;
    adv_pace_boot(&a, t0, PAIRED);
    assert(stage(&a, t0, PAIRED) == ADV_PACE_STAGE_FAST);
    itvl(&a, t0, PAIRED, true, 48, 80);          /* 30-50 ms */
    itvl(&a, t0, PAIRED, false, 48, 80);         /* Link's turn paces too */
    assert(adv_pace_next_change_us(&a, t0, PAIRED) == t0 + 30 * S);
    assert(stage(&a, t0 + 29 * S, PAIRED) == ADV_PACE_STAGE_FAST);
    assert(stage(&a, t0 + 30 * S, PAIRED) == ADV_PACE_STAGE_SLOW);
    itvl(&a, t0 + 60 * S, PAIRED, true, 668, 668);   /* 417.5 ms */
    assert(adv_pace_next_change_us(&a, t0 + 60 * S, PAIRED) == t0 + 15 * MIN);
    assert(stage(&a, t0 + 15 * MIN - S, PAIRED) == ADV_PACE_STAGE_SLOW);
    assert(stage(&a, t0 + 15 * MIN, PAIRED) == ADV_PACE_STAGE_1S);
    itvl(&a, t0 + 15 * MIN, PAIRED, true, 1600, 1600);
    assert(adv_pace_next_change_us(&a, t0 + 15 * MIN, PAIRED) == t0 + 60 * MIN);
    assert(stage(&a, t0 + 60 * MIN - S, PAIRED) == ADV_PACE_STAGE_1S);
    /* Duty: 10 s on at 1 s, 50 s off, anchored at 60 min. */
    assert(stage(&a, t0 + 60 * MIN, PAIRED) == ADV_PACE_STAGE_DUTY_ON);
    assert(stage(&a, t0 + 60 * MIN + 9 * S, PAIRED) == ADV_PACE_STAGE_DUTY_ON);
    itvl(&a, t0 + 60 * MIN, PAIRED, true, 1600, 1600);
    assert(adv_pace_next_change_us(&a, t0 + 60 * MIN, PAIRED) == t0 + 60 * MIN + 10 * S);
    assert(stage(&a, t0 + 60 * MIN + 10 * S, PAIRED) == ADV_PACE_STAGE_DUTY_OFF);
    assert(stage(&a, t0 + 60 * MIN + 59 * S, PAIRED) == ADV_PACE_STAGE_DUTY_OFF);
    assert(adv_pace_next_change_us(&a, t0 + 60 * MIN + 10 * S, PAIRED) == t0 + 61 * MIN);
    assert(stage(&a, t0 + 61 * MIN, PAIRED) == ADV_PACE_STAGE_DUTY_ON);
    assert(stage(&a, t0 + 24 * 60 * MIN, PAIRED) == ADV_PACE_STAGE_DUTY_ON);
    /* Turns lengthen at slow intervals so each payload gets packets out. */
    assert(adv_pace_turn_ms(&a, t0, PAIRED) == 1500);
    assert(adv_pace_turn_ms(&a, t0 + 60 * S, PAIRED) == 1500);
    assert(adv_pace_turn_ms(&a, t0 + 15 * MIN, PAIRED) == 5000);
    assert(adv_pace_turn_ms(&a, t0 + 60 * MIN, PAIRED) == 5000);

    /* A talk press in a duty off window: fast at once, clock restarted,
     * so 31 s later it is 417.5 ms, not back to duty. */
    int64_t press = t0 + 60 * MIN + 30 * S;
    assert(stage(&a, press, PAIRED) == ADV_PACE_STAGE_DUTY_OFF);
    assert(adv_pace_press(&a, press, PAIRED, "talk press"));
    assert(stage(&a, press, PAIRED) == ADV_PACE_STAGE_FAST);
    assert(stage(&a, press + 31 * S, PAIRED) == ADV_PACE_STAGE_SLOW);
    assert(stage(&a, press + 15 * MIN, PAIRED) == ADV_PACE_STAGE_1S);

    /* A disconnect re-arms fast and restarts the clock. */
    adv_pace_t b = {0};
    adv_pace_boot(&b, t0, PAIRED);
    assert(adv_pace_disconnect(&b, t0 + 20 * MIN, PAIRED));
    assert(stage(&b, t0 + 20 * MIN, PAIRED) == ADV_PACE_STAGE_FAST);
    assert(stage(&b, t0 + 20 * MIN + 31 * S, PAIRED) == ADV_PACE_STAGE_SLOW);
    assert(stage(&b, t0 + 35 * MIN, PAIRED) == ADV_PACE_STAGE_1S);

    /* Flap damping: the 4th disconnect inside 10 min gets no fast
     * window; once the window slides past, fast returns. */
    adv_pace_t c = {0};
    adv_pace_boot(&c, t0, PAIRED);
    assert(adv_pace_disconnect(&c, t0 + 60 * S, PAIRED));
    assert(adv_pace_disconnect(&c, t0 + 120 * S, PAIRED));
    assert(adv_pace_disconnect(&c, t0 + 180 * S, PAIRED));       /* 3 in 10 min: still fast */
    assert(!adv_pace_disconnect(&c, t0 + 240 * S, PAIRED));      /* 4th: damped */
    assert(stage(&c, t0 + 240 * S, PAIRED) == ADV_PACE_STAGE_SLOW);
    assert(!adv_pace_disconnect(&c, t0 + 300 * S, PAIRED));      /* still flapping */
    assert(adv_pace_disconnect(&c, t0 + 901 * S, PAIRED));       /* window slid past */
    assert(stage(&c, t0 + 901 * S, PAIRED) == ADV_PACE_STAGE_FAST);

    /* Repeated talk presses damp the same way; a damped press still
     * opens a wake window in the duty cycle (seeded state: in service
     * an undamped press restarts the clock, so this is the defence for
     * presses banked across a mode change). */
    adv_pace_t d = {0};
    adv_pace_boot(&d, t0, PAIRED);
    assert(adv_pace_press(&d, t0 + 60 * S, PAIRED, "talk press"));
    assert(adv_pace_press(&d, t0 + 120 * S, PAIRED, "talk press"));
    assert(adv_pace_press(&d, t0 + 180 * S, PAIRED, "talk press"));
    d.disconnected_since_us = t0 - 61 * MIN - 30 * S;   /* long disconnected, duty-cycled */
    d.fast_until_us = 0;
    assert(stage(&d, t0 + 240 * S, PAIRED) == ADV_PACE_STAGE_DUTY_OFF);
    assert(!adv_pace_press(&d, t0 + 240 * S, PAIRED, "talk press"));   /* 4th press: damped */
    assert(stage(&d, t0 + 240 * S, PAIRED) == ADV_PACE_STAGE_DUTY_ON); /* but awake */
    itvl(&d, t0 + 240 * S, PAIRED, true, 1600, 1600);                  /* at 1 s, not fast */
    assert(stage(&d, t0 + 300 * S, PAIRED) == ADV_PACE_STAGE_DUTY_OFF); /* wake over */

    /* Connected: no fast window, no clock, no next change. */
    adv_pace_connected(&b, PAIRED);
    assert(!adv_pace_fast(&b, t0 + 20 * MIN));
    assert(adv_pace_next_change_us(&b, t0 + 20 * MIN, PAIRED) == 0);

    /* Unpaired: fast 5 min (Link at NimBLE's default, the companion's
     * turn 100-150 ms as before), 1 s, duty-cycled at 30 min. */
    adv_pace_t e = {0};
    adv_pace_boot(&e, t0, UNPAIRED);
    assert(stage(&e, t0, UNPAIRED) == ADV_PACE_STAGE_FAST);
    itvl(&e, t0, UNPAIRED, false, 0, 0);
    itvl(&e, t0, UNPAIRED, true, 160, 240);
    assert(stage(&e, t0 + 5 * MIN - S, UNPAIRED) == ADV_PACE_STAGE_FAST);
    assert(stage(&e, t0 + 5 * MIN, UNPAIRED) == ADV_PACE_STAGE_1S);
    itvl(&e, t0 + 5 * MIN, UNPAIRED, false, 1600, 1600);
    itvl(&e, t0 + 5 * MIN, UNPAIRED, true, 1600, 1600);
    assert(adv_pace_next_change_us(&e, t0 + 5 * MIN, UNPAIRED) == t0 + 30 * MIN);
    assert(stage(&e, t0 + 30 * MIN - S, UNPAIRED) == ADV_PACE_STAGE_1S);
    assert(stage(&e, t0 + 30 * MIN, UNPAIRED) == ADV_PACE_STAGE_DUTY_ON);
    assert(stage(&e, t0 + 30 * MIN + 10 * S, UNPAIRED) == ADV_PACE_STAGE_DUTY_OFF);
    assert(stage(&e, t0 + 31 * MIN, UNPAIRED) == ADV_PACE_STAGE_DUTY_ON);
    /* Entering setup again re-arms the 5 min fast window. */
    adv_pace_setup_begin(&e, t0 + 40 * MIN);
    assert(stage(&e, t0 + 40 * MIN, UNPAIRED) == ADV_PACE_STAGE_FAST);
    assert(stage(&e, t0 + 45 * MIN, UNPAIRED) == ADV_PACE_STAGE_1S);
    /* A damped unpaired disconnect goes straight to 1 s. */
    adv_pace_t f = {0};
    adv_pace_boot(&f, t0, UNPAIRED);
    assert(adv_pace_disconnect(&f, t0 + 60 * S, UNPAIRED));
    assert(stage(&f, t0 + 4 * MIN, UNPAIRED) == ADV_PACE_STAGE_FAST);   /* 5 min from the loss */
    assert(adv_pace_disconnect(&f, t0 + 120 * S, UNPAIRED));
    assert(adv_pace_disconnect(&f, t0 + 180 * S, UNPAIRED));
    assert(!adv_pace_disconnect(&f, t0 + 240 * S, UNPAIRED));
    assert(stage(&f, t0 + 240 * S, UNPAIRED) == ADV_PACE_STAGE_1S);

    /* First sight of unpaired advertising (no trigger) grants fast;
     * setup completing under it clamps paired fast to 30 s. */
    adv_pace_t g = {0};
    adv_pace_note(&g, t0, UNPAIRED);
    assert(stage(&g, t0 + 4 * MIN, UNPAIRED) == ADV_PACE_STAGE_FAST);
    adv_pace_note(&g, t0 + 60 * S, PAIRED);   /* setup completed a minute in */
    assert(stage(&g, t0 + 89 * S, PAIRED) == ADV_PACE_STAGE_FAST);
    assert(stage(&g, t0 + 91 * S, PAIRED) == ADV_PACE_STAGE_SLOW);

    printf("ok\n");
    return 0;
}
"""


class AdvPaceTest(unittest.TestCase):
    def test_staged_intervals_duty_cycle_and_flap_damping(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "adv_pace_harness.c"
            source.write_text(HARNESS)
            binary = Path(tmp) / "adv-pace"
            built = subprocess.run(
                [*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-O2",
                 "-Wall", "-Wextra", "-Werror",
                 *sanitizer_flags(),
                 "-I", str(ROOT / "main"),
                 str(source),
                 "-o", str(binary)], capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            ran = subprocess.run([str(binary)], capture_output=True, text=True)
            self.assertEqual(ran.returncode, 0, ran.stdout + ran.stderr)
            self.assertIn("ok", ran.stdout)


if __name__ == "__main__":
    unittest.main()
