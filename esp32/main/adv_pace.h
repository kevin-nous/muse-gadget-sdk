/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

/*
 * The advertising pace: how hard the gadget shouts for its phone, staged
 * down the longer nobody answers, so a stick left disconnected (or never
 * set up) goes virtually off instead of advertising fast forever. Pure,
 * for the host tests: ble_server.c keeps one, arms a one-shot callout for
 * the next stage change and restarts (or stops) advertising to match.
 *
 * Set up (the companion's payload, and Link's turn beside it):
 *   fast 30-50 ms for 30 s after boot, a disconnect and a talk press with
 *   no app; then Apple's recommended 417.5 ms (318.75 and 546.25 ms are
 *   the other choices); 1 s once disconnected 15 min; duty-cycled once
 *   disconnected 60 min: 10 s on at 1 s, 50 s off. A talk press is user
 *   intent: it re-arms fast and restarts the disconnected clock, so the
 *   phone gets a real chance to find the stick on demand.
 *
 * Not set up (Link setup's payload, and the companion's turn beside it):
 *   fast for 5 min after boot, setup being entered, a disconnect and a
 *   talk press (Link at NimBLE's fast default, the companion's turn at
 *   its usual 100-150 ms); then 1 s; duty-cycled (10 s on at 1 s, 50 s
 *   off) once unpaired 30 min. Setup stays findable, just slower.
 *
 * Flap damping: more than 3 disconnects in 10 min (a phone at the edge
 * of range) suppresses the fast window -- advertising restarts at the
 * stage interval instead, so flapping cannot hold it fast indefinitely.
 * Repeated talk presses with no app are damped the same way, except a
 * damped press still opens a 30 s duty-cycle window at the stage
 * interval: pressing the button always does something.
 */

#include <stdbool.h>
#include <stdint.h>

#define ADV_PACE_FAST_US (30LL * 1000 * 1000)          /* set up: the fast window */
#define ADV_PACE_SETUP_FAST_US (5LL * 60 * 1000 * 1000) /* unpaired: the fast window */
#define ADV_PACE_1S_AFTER_US (15LL * 60 * 1000 * 1000)  /* set up: 417.5 ms -> 1 s */
#define ADV_PACE_DUTY_AFTER_US (60LL * 60 * 1000 * 1000) /* set up: 1 s -> duty-cycled */
#define ADV_PACE_SETUP_DUTY_AFTER_US (30LL * 60 * 1000 * 1000) /* unpaired: 1 s -> duty-cycled */
#define ADV_PACE_DUTY_PERIOD_US (60LL * 1000 * 1000)
#define ADV_PACE_DUTY_ON_US (10LL * 1000 * 1000)
#define ADV_PACE_WAKE_US (30LL * 1000 * 1000)          /* a damped press's duty window */
#define ADV_PACE_FLAP_WINDOW_US (10LL * 60 * 1000 * 1000)
#define ADV_PACE_FLAP_MAX 3                             /* more than this in the window damps */

#define ADV_PACE_FAST_ITVL_MIN 48   /* 0.625 ms units: 30 ms */
#define ADV_PACE_FAST_ITVL_MAX 80   /* 50 ms */
#define ADV_PACE_SETUP_TURN_ITVL_MIN 160  /* 100 ms: the companion's turn before setup, as before */
#define ADV_PACE_SETUP_TURN_ITVL_MAX 240  /* 150 ms */
#define ADV_PACE_SLOW_ITVL 668      /* 417.5 ms */
#define ADV_PACE_1S_ITVL 1600       /* 1 s, and the duty window's interval */

typedef enum {
    ADV_PACE_MODE_PAIRED,    /* set up: the companion is who we shout for */
    ADV_PACE_MODE_UNPAIRED,  /* not set up: Link setup is who we shout for */
} adv_pace_mode_t;

typedef enum {
    ADV_PACE_STAGE_FAST,
    ADV_PACE_STAGE_SLOW,     /* 417.5 ms (set up only) */
    ADV_PACE_STAGE_1S,
    ADV_PACE_STAGE_DUTY_ON,  /* duty-cycled, in the on window (or a press's wake window) */
    ADV_PACE_STAGE_DUTY_OFF, /* duty-cycled, off the air */
} adv_pace_stage_t;

typedef struct {
    int64_t fast_until_us;         /* the fast window's end (0: none) */
    int64_t wake_until_us;         /* a damped press's duty window's end (0: none) */
    int64_t disconnected_since_us; /* the stage clock, set up (disc_clock_on) */
    int64_t unpaired_since_us;     /* the stage clock, unpaired (unpaired_clock_on) */
    bool disc_clock_on;
    bool unpaired_clock_on;
    int64_t disconnects[ADV_PACE_FLAP_MAX + 1]; /* the last few, oldest first */
    uint8_t n_disconnects;
    int64_t presses[ADV_PACE_FLAP_MAX + 1];
    uint8_t n_presses;
    const char *why;               /* the fast window's trigger, for the log */
} adv_pace_t;

/* Record an event in a last-few ring; true when it is more than
 * ADV_PACE_FLAP_MAX inside the flap window (this one included): damped. */
static inline bool adv_pace_flap(int64_t *ring, uint8_t *n, int64_t now_us)
{
    if (*n == ADV_PACE_FLAP_MAX + 1) {
        for (int i = 1; i < ADV_PACE_FLAP_MAX + 1; i++) ring[i - 1] = ring[i];
        (*n)--;
    }
    ring[(*n)++] = now_us;
    int in_window = 0;
    for (int i = 0; i < *n; i++) {
        if (now_us - ring[i] < ADV_PACE_FLAP_WINDOW_US) in_window++;
    }
    return in_window > ADV_PACE_FLAP_MAX;
}

static inline int64_t adv_pace_fast_span(adv_pace_mode_t mode)
{
    return mode == ADV_PACE_MODE_UNPAIRED ? ADV_PACE_SETUP_FAST_US : ADV_PACE_FAST_US;
}

static inline void adv_pace_arm_fast(adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode, const char *why)
{
    a->fast_until_us = now_us + adv_pace_fast_span(mode);
    a->why = why;
}

static inline void adv_pace_restart_clock(adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode)
{
    if (mode == ADV_PACE_MODE_UNPAIRED) {
        a->unpaired_since_us = now_us;
        a->unpaired_clock_on = true;
    } else {
        a->disconnected_since_us = now_us;
        a->disc_clock_on = true;
        a->unpaired_clock_on = false;   /* set up: no unpaired clock */
    }
}

/* Boot (host sync): fast, and the stage clock starts. Never damped. */
static inline void adv_pace_boot(adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode)
{
    adv_pace_restart_clock(a, now_us, mode);
    adv_pace_arm_fast(a, now_us, mode, "boot");
}

/* Setup being entered while unpaired (ble_server_begin_advertising):
 * fast for 5 min, the unpaired clock restarted. Explicit, never damped;
 * the caller only calls it on the transition into advertising. */
static inline void adv_pace_setup_begin(adv_pace_t *a, int64_t now_us)
{
    adv_pace_restart_clock(a, now_us, ADV_PACE_MODE_UNPAIRED);
    adv_pace_arm_fast(a, now_us, ADV_PACE_MODE_UNPAIRED, "setup");
}

/* A link was lost (or a connection attempt failed): the stage clock
 * restarts and advertising is fast again, unless flapping damps it.
 * Returns true when the fast window was granted. */
static inline bool adv_pace_disconnect(adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode)
{
    bool damped = adv_pace_flap(a->disconnects, &a->n_disconnects, now_us);
    adv_pace_restart_clock(a, now_us, mode);
    a->wake_until_us = 0;
    if (damped) {
        a->fast_until_us = 0;
        a->why = "disconnect (flap-damped)";
        return false;
    }
    adv_pace_arm_fast(a, now_us, mode, "disconnect");
    return true;
}

/* A talk press with no app connected: user intent, so fast again and
 * the stage clock restarted -- unless repeated no-app presses damp it,
 * when it only opens a wake window in the duty cycle. Returns true when
 * the fast window was granted. */
static inline bool adv_pace_press(adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode, const char *why)
{
    bool damped = adv_pace_flap(a->presses, &a->n_presses, now_us);
    if (damped) {
        a->wake_until_us = now_us + ADV_PACE_WAKE_US;
        a->why = why;
        return false;
    }
    adv_pace_restart_clock(a, now_us, mode);
    a->wake_until_us = 0;
    adv_pace_arm_fast(a, now_us, mode, why);
    return true;
}

/* A link is up: no fast window, no disconnected clock. The flap rings
 * stay (a link that drops again soon is still flapping); the unpaired
 * clock stays too while unpaired (a setup attempt in progress), and is
 * dropped once set up. */
static inline void adv_pace_connected(adv_pace_t *a, adv_pace_mode_t mode)
{
    a->fast_until_us = 0;
    a->wake_until_us = 0;
    a->disc_clock_on = false;
    if (mode == ADV_PACE_MODE_PAIRED) a->unpaired_clock_on = false;
}

/* Advertising is being (re)started in this mode with no trigger of its
 * own (a turn, a refresh, setup completing under it): make sure the
 * stage clock is running. First sight of unpaired advertising grants
 * the 5 min fast window, as entering setup does. */
static inline void adv_pace_note(adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode)
{
    if (mode == ADV_PACE_MODE_UNPAIRED) {
        if (!a->unpaired_clock_on) {
            adv_pace_restart_clock(a, now_us, mode);
            if (a->fast_until_us < now_us + ADV_PACE_SETUP_FAST_US) {
                adv_pace_arm_fast(a, now_us, mode, "setup");
            }
        }
    } else {
        a->unpaired_clock_on = false;
        if (!a->disc_clock_on) adv_pace_restart_clock(a, now_us, mode);
        /* Setup completing under an unpaired fast window: the phone is
         * here, but paired fast is 30 s, not the unpaired 5 min. */
        if (a->fast_until_us > now_us + ADV_PACE_FAST_US) a->fast_until_us = now_us + ADV_PACE_FAST_US;
    }
}

/* When the duty cycle starts in this mode (its anchor), or 0 while the
 * stage clock isn't running. */
static inline int64_t adv_pace_duty_anchor(const adv_pace_t *a, adv_pace_mode_t mode)
{
    if (mode == ADV_PACE_MODE_UNPAIRED) {
        return a->unpaired_clock_on ? a->unpaired_since_us + ADV_PACE_SETUP_DUTY_AFTER_US : 0;
    }
    return a->disc_clock_on ? a->disconnected_since_us + ADV_PACE_DUTY_AFTER_US : 0;
}

static inline adv_pace_stage_t adv_pace_stage(const adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode)
{
    if (now_us < a->fast_until_us) return ADV_PACE_STAGE_FAST;
    int64_t anchor = adv_pace_duty_anchor(a, mode);
    if (anchor && now_us >= anchor) {
        if (now_us < a->wake_until_us) return ADV_PACE_STAGE_DUTY_ON;
        int64_t phase = (now_us - anchor) % ADV_PACE_DUTY_PERIOD_US;
        return phase < ADV_PACE_DUTY_ON_US ? ADV_PACE_STAGE_DUTY_ON : ADV_PACE_STAGE_DUTY_OFF;
    }
    if (mode == ADV_PACE_MODE_UNPAIRED) return ADV_PACE_STAGE_1S;
    if (a->disc_clock_on && now_us - a->disconnected_since_us >= ADV_PACE_1S_AFTER_US) {
        return ADV_PACE_STAGE_1S;
    }
    return ADV_PACE_STAGE_SLOW;
}

static inline bool adv_pace_fast(const adv_pace_t *a, int64_t now_us)
{
    return now_us < a->fast_until_us;
}

/* The interval to advertise at now_us, 0.625 ms units. companion: the
 * companion's payload (its turn), else Link's. Unpaired and fast, Link
 * keeps NimBLE's fast default (0, 0) and the companion its 100-150 ms
 * turn, exactly as before pacing; every slower stage paces both. */
static inline void adv_pace_itvl(const adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode,
                                 bool companion, uint16_t *min, uint16_t *max)
{
    switch (adv_pace_stage(a, now_us, mode)) {
        case ADV_PACE_STAGE_FAST:
            if (mode == ADV_PACE_MODE_UNPAIRED) {
                *min = companion ? ADV_PACE_SETUP_TURN_ITVL_MIN : 0;
                *max = companion ? ADV_PACE_SETUP_TURN_ITVL_MAX : 0;
            } else {
                *min = ADV_PACE_FAST_ITVL_MIN;
                *max = ADV_PACE_FAST_ITVL_MAX;
            }
            break;
        case ADV_PACE_STAGE_SLOW:
            *min = *max = ADV_PACE_SLOW_ITVL;
            break;
        default:   /* 1 s, and the duty window (off: unused, advertising is held) */
            *min = *max = ADV_PACE_1S_ITVL;
            break;
    }
}

/* How long each payload's turn lasts while Link and the companion take
 * turns: at a 1 s interval a 1.5 s turn is a packet or two, so slow
 * stages take 5 s turns (the duty window fits both). */
static inline int32_t adv_pace_turn_ms(const adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode)
{
    adv_pace_stage_t stage = adv_pace_stage(a, now_us, mode);
    return stage == ADV_PACE_STAGE_FAST || stage == ADV_PACE_STAGE_SLOW ? 1500 : 5000;
}

/* The next time the stage changes, for the callout; 0: no change is
 * coming (connected, or no stage clock). */
static inline int64_t adv_pace_next_change_us(const adv_pace_t *a, int64_t now_us, adv_pace_mode_t mode)
{
    int64_t next = 0;
    int64_t candidates[5];
    int n = 0;
    candidates[n++] = a->fast_until_us;
    candidates[n++] = a->wake_until_us;
    if (mode == ADV_PACE_MODE_UNPAIRED) {
        if (a->unpaired_clock_on) {
            candidates[n++] = a->unpaired_since_us + ADV_PACE_SETUP_FAST_US;
            candidates[n++] = a->unpaired_since_us + ADV_PACE_SETUP_DUTY_AFTER_US;
        }
    } else if (a->disc_clock_on) {
        candidates[n++] = a->disconnected_since_us + ADV_PACE_1S_AFTER_US;
        candidates[n++] = a->disconnected_since_us + ADV_PACE_DUTY_AFTER_US;
    }
    for (int i = 0; i < n; i++) {
        if (candidates[i] > now_us && (!next || candidates[i] < next)) next = candidates[i];
    }
    int64_t anchor = adv_pace_duty_anchor(a, mode);
    if (anchor && now_us >= anchor) {
        int64_t phase = (now_us - anchor) % ADV_PACE_DUTY_PERIOD_US;
        int64_t edge = phase < ADV_PACE_DUTY_ON_US
                           ? now_us + (ADV_PACE_DUTY_ON_US - phase)
                           : now_us + (ADV_PACE_DUTY_PERIOD_US - phase);
        if (!next || edge < next) next = edge;
    }
    return next;
}

static inline const char *adv_pace_stage_name(adv_pace_stage_t stage, adv_pace_mode_t mode)
{
    switch (stage) {
        case ADV_PACE_STAGE_FAST:
            return mode == ADV_PACE_MODE_UNPAIRED ? "setup fast" : "fast 30-50 ms";
        case ADV_PACE_STAGE_SLOW: return "417.5 ms";
        case ADV_PACE_STAGE_1S: return "1 s";
        case ADV_PACE_STAGE_DUTY_ON: return "duty on (1 s, 10 s window)";
        case ADV_PACE_STAGE_DUTY_OFF: return "duty off (50 s)";
    }
    return "?";
}
