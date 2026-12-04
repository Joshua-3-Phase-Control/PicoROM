// Misfire detection (misfire.h; DME-Sim's docs/Paired_Misfires.md, format 39): L2's part, in bank 2.
//
// Each tick (faults_tick, on a tick not run again) L2 reads the edges the bus level wrote since the last (to those
// written as the tick's counts were taken, so that a slip in their windows is in the counts): two
// consecutive edges (their counts a firing's teeth apart) give the window between them, four times its time T in
// us (the sums' difference, t); with six windows in a row, the newest window's firing n:
//   LU = (4 (t_n - t_n-1) - (t_n - t_n-4)) x 16384 / t_n, 1/65536 (as T: its share of the window, less the steady
//   trend's), less its pair's spacing;
//   the trend before it (t_n-1 - t_n-5) x 16384 / t_n-1: a firing's share of the steady change over the four windows
//   before n, within Cal_MisfireTrend (a snap) and, for the check, within Misfire_Limit: where an acceleration ends
//   at once the next firings' LU rises by up to three quarters of it, as a misfire's would.
// Both compared as products, with no division (L2's room): x x 16384 / t over a limit as x x 2^9 over the limit
// x (t / 32), t / 32 at least 535 (7,000 rpm), so the limit within 0.2%; the products within 2^31 for windows under
// 2^19 us (from 230 rpm or so: slower ones aren't checked).
// Misfire_Air and Misfire_Limit are looked up only for a firing that could be checked (none in a snap), Misfire_Air
// again only when the speed has moved by 1/32 since, Misfire_Limit when the speed has or the air of a firing has
// by 1/16 (steady running: none).
// A firing is checked once Cal_MisfireSettle firings in a row could be (a cut's resume, a return to step, a slip,
// a snap: the windows the LU and its trend span held a burn, their teeth counted; a tick that can't check starts
// the row again, firings or none); it misfired when its LU is over Misfire_Limit (by speed x the air of a
// firing). Its letter's count one more (the log's, wrapping at 256).
// In the overrun cut (FuelCut with the idle contact closed, Cal_MisfireSettle firings into it, nothing burning)
// each pair's LU (divided: the overrun checks nothing) is summed instead; once both pairs have Cal_MisfireLearn
// firings, each pair's mean is its spacing, in use at once and kept (the store's fourth kind: the ring's error,
// one ratio between the two pairs' windows, LU alternating by twice it). Each overrun learns it again (the
// owner's: "learnt and kept, but also relearn each time").
// The window: the firings timed; at Cal_MisfireWindow revolutions it ends, tested if at least half its firings
// were checked, each place over Cal_MisfireRate (its misfires against its firings checked) told to the codes
// (faults.cpp: 1171 a place of cylinders 1 and 4, 1172 of 2 and 3, 1173 both pairs).

#include "misfire.h"

#if defined(FEATURE_MAP_UNIT)

#include <stdio.h>

#include "map_unit.h"
#include "store.h"
#include "str_util.h"
#include "unit_ram.h"
#include "unit_tasks.h"

static constexpr uint32_t LETTERS = 4;            // the places in 720 degrees, A to D
static constexpr uint32_t HISTORY = 6;            // the windows an LU and the trend before it take: t_n to t_n-5
static constexpr uint32_t SPACING_LAYOUT = 1;     // the kept bytes' layout: each pair's spacing, a word, high first
static constexpr int32_t SATURATED = 1 << 20;     // an LU past what a firing can mean (a stall, a crank's start)

MisfireRing misfire_ring BANK2_DATA = {};

struct Misfire
{
    // Read by DME-Sim (its tests take these offsets): the counts, then the state.
    volatile uint32_t runs;            // 0: ticks worked
    volatile uint32_t timed;           // 4: firings timed (an LU made)
    volatile uint32_t checked;         // 8: firings checked
    volatile uint32_t misfires;        // 12: misfires seen
    volatile uint32_t windows;         // 16: windows ended
    volatile uint32_t learnt;          // 20: spacings learnt (both pairs' means taken)
    volatile int32_t lu;               // 24: the last LU the overrun learnt from, its spacing off (1/65536)
    volatile int32_t limit;            // 28: Misfire_Limit as last looked up (1/65536)
    volatile int32_t spacing[2];       // 32, 36: each pair's spacing in use (1/65536): A and D, B and C
    volatile uint32_t lost;            // 40: edges lost (the ring overrun, or not four teeth in a row)
    volatile uint32_t air;             // 44: Misfire_Air as last looked up (0.1 mg)
    volatile uint8_t counts[LETTERS];  // 48: each letter's misfires, wrapping at 256 (the log's)
    uint32_t window_firings;           // 52: the window's firings timed
    uint32_t window_checked[LETTERS];  // 56: its firings checked, by letter
    uint32_t window_misfires[LETTERS]; // 72: its misfires, by letter
    // The table's.
    bool on;
    uint32_t limit_id, air_id, live_at, teeth, per_turn;
    uint32_t edge, settle, learn, window, rate, trend;
    // L2's own.
    uint32_t out;                      // edges read
    bool last_valid;                   // the edge before, if read: its sum, count and letter
    uint32_t last_sum, last_count, last_letter;
    uint32_t t[HISTORY];               // the windows' times in a row (four times T, us), t[0] the newest
    uint32_t in_row;                   // windows timed in a row (to HISTORY)
    uint32_t clean;                    // firings in a row that could be checked
    uint32_t cut;                      // firings in a row in the overrun cut
    int32_t learn_sum[2];              // the overrun's LU summed by pair, and their firings
    uint32_t learn_n[2];
    bool due;                          // a window ended, not yet told: its result
    MisfireWindow result;
    bool cached;                       // the lookups made at at_speed and at_air
    uint32_t at_speed, at_air;
};

static Misfire misfire BANK2_DATA = {};

static const uint8_t *misfire_rom BANK2_DATA = nullptr;

static __force_inline uint32_t at(uint32_t address)
{
    return misfire_rom[address & 0xFFFF];
}

static __force_inline uint32_t word(uint32_t address)
{
    return at(address) << 8 | at(address + 1);
}

static __force_inline uint32_t up(uint32_t count, uint32_t most)
{
    return count < most ? count + 1 : most;
}

// A letter's pair: A and D (cylinders 1 and 4) 0, B and C (2 and 3) 1.
static __force_inline uint32_t pair_of(uint32_t letter)
{
    return (letter ^ letter >> 1) & 1;
}

// x x 16384 / d (1/65536 of a window, t its four times), signed; past 2^18 (a quarter of a window over a firing,
// none a misfire makes) saturated.
static int32_t BANK2_CODE(scaled)(int32_t x, uint32_t d)
{
    uint32_t a = x < 0 ? -x : x;
    if (a >= 1u << 18 || d == 0)
        return x < 0 ? -SATURATED : SATURATED;
    int32_t q = map_unit_divide32(a << 14, d);
    return x < 0 ? -q : q;
}

// A signed mean (x / n, n not 0).
static int32_t BANK2_CODE(mean)(int32_t x, uint32_t n)
{
    int32_t q = map_unit_divide32(x < 0 ? -x : x, n);
    return x < 0 ? -q : q;
}

// The window from nothing: a drive's start.
static void BANK2_CODE(window_reset)()
{
    Misfire &m = misfire;
    m.window_firings = 0;
    for (uint32_t l = 0; l < LETTERS; l++)
        m.window_checked[l] = m.window_misfires[l] = 0;
}

// The overrun's learning from nothing.
static void BANK2_CODE(learn_reset)()
{
    Misfire &m = misfire;
    if ((m.cut | m.learn_n[0] | m.learn_n[1]) == 0)
        return;
    m.cut = 0;
    m.learn_sum[0] = m.learn_sum[1] = 0;
    m.learn_n[0] = m.learn_n[1] = 0;
}

// The window's end: tested if at least half its firings were checked; each letter over the rate.
static void BANK2_CODE(window_end)()
{
    Misfire &m = misfire;
    uint32_t checked = 0, over = 0;
    for (uint32_t l = 0; l < LETTERS; l++)
    {
        uint32_t n = m.window_checked[l];
        checked += n;
        if (n != 0 && m.window_misfires[l] * 65536 > m.rate * n)
            over |= 1u << l;
    }
    m.result.tested = 2 * checked >= m.window_firings;
    m.result.over = over;
    m.due = true;
    m.windows = m.windows + 1;
    window_reset();
}

// Misfire's own values 9Bh and 9Ch: the counts A to D (the log's Misfire A to D).
static void BANK2_CODE(own_counts)()
{
    const Misfire &m = misfire;
    uint32_t *own = map_unit_owns.own;
    own[MAP_UNIT_MISFIRE - MAP_UNIT_SPEED] = m.counts[0] << 8 | m.counts[1];
    own[MAP_UNIT_MISFIRE + 1 - MAP_UNIT_SPEED] = m.counts[2] << 8 | m.counts[3];
}

// Whether a value has moved from where it was by more than 1 / 2^shift of that.
static __force_inline bool moved(uint32_t value, uint32_t at, uint32_t shift)
{
    return (value > at ? value - at : at - value) << shift > at;
}

// Misfire_Air at the tick's speed, again when it has moved by 1/32; Misfire_Limit at the speed and the air of a
// firing, again when the speed has or the air has by 1/16 (each a map of the image's: 1 and 2 us).
static void BANK2_CODE(refresh)(const MisfireNow &now)
{
    Misfire &m = misfire;
    uint32_t speed = now.speed, air = now.air;
    bool speed_moved = !m.cached || moved(speed, m.at_speed, 5);
    if (speed_moved)
    {
        m.at_speed = speed;
        m.air = unit_map_value(m.air_id, now.bytes, map_unit_owns.own) & 0xFFFF;
    }
    if (speed_moved || moved(air, m.at_air, 4))
    {
        m.at_air = air;
        m.limit = unit_map_value(m.limit_id, now.bytes, map_unit_owns.own) & 0xFFFF;
    }
    m.cached = true;
}

// Firing n timed, the newest window's (t[0], its letter's): its check, or the spacing's learning in the overrun
// cut. (Products for x x 16384 / t: misfire.cpp's head.)
static void BANK2_CODE(firing)(uint32_t letter, const MisfireNow &now)
{
    Misfire &m = misfire;
    uint32_t t0 = m.t[0], t1 = m.t[1];
    int32_t change = (int32_t)(t1 - m.t[5]);                    // (the four windows before this one)
    if (change < 0)
        change = -change;
    int32_t x = 4 * (int32_t)(t0 - t1) - (int32_t)(t0 - m.t[4]);
    bool fits = x < 1 << 18 && x > -(1 << 18);                  // (past it: a stall, a crank's start)
    uint32_t p = pair_of(letter);
    m.timed = m.timed + 1;
    int32_t before = change * 512, scale = (int32_t)(t1 >> 5);  // (change under 2^18 as tested first)
    bool steady = (t0 | t1) < 1u << 19 && change < 1 << 18      // (under 230 rpm or so: none)
                  && before <= (int32_t)m.trend * scale;
    bool checkable = false;
    int32_t limit = 0;
    if (now.check && steady)
    {
        refresh(now);
        limit = m.limit;
        checkable = now.air >= m.air && before <= limit * scale; // (Misfire_Air; the trend within the limit)
    }
    m.clean = checkable ? up(m.clean, 0xFFFF) : 0;
    if (m.clean > m.settle)
    {
        m.checked = m.checked + 1;
        m.window_checked[letter]++;
        int32_t over = (limit + m.spacing[p]) * (int32_t)(t0 >> 5);   // (the limit, its spacing back on)
        if (x >= 1 << 18 || (fits && x * 512 > over))           // (its LU over the limit)
        {
            m.misfires = m.misfires + 1;
            m.window_misfires[letter]++;
            m.counts[letter] = (m.counts[letter] + 1) & 0xFF;
        }
    }
    if (now.overrun && steady)
    {
        m.cut = up(m.cut, 0xFFFF);
        if (m.cut > m.settle && fits)
        {
            int32_t raw = scaled(x, t0);
            m.lu = raw - m.spacing[p];
            m.learn_sum[p] += raw;
            m.learn_n[p]++;
            if (m.learn_n[0] >= m.learn && m.learn_n[1] >= m.learn)
            {
                m.spacing[0] = mean(m.learn_sum[0], m.learn_n[0]);
                m.spacing[1] = mean(m.learn_sum[1], m.learn_n[1]);
                m.learnt = m.learnt + 1;
                m.learn_sum[0] = m.learn_sum[1] = 0;
                m.learn_n[0] = m.learn_n[1] = 0;
            }
        }
    }
    else
        learn_reset();
    if (++m.window_firings >= m.window * m.per_turn)
        window_end();
}

void BANK2_CODE(misfire_tick)(const MisfireNow &now)
{
    Misfire &m = misfire;
    if (!m.on)
        return;
    m.runs = m.runs + 1;
    if (now.started)                                            // a new drive: the window, the learning and the
    {                                                           //   counts from nothing (the spacing kept)
        window_reset();
        learn_reset();
        m.clean = 0;
        m.due = false;
        for (uint32_t l = 0; l < LETTERS; l++)
            m.counts[l] = 0;
        own_counts();
    }
    if (!now.overrun)                                           // (the overrun's learning from nothing)
        learn_reset();
    if (!now.check)                                             // (the row from nothing: a cut, a slip, ...)
        m.clean = 0;
    uint32_t in = now.edges, out = m.out;                       // (read with the counts, interrupts held off)
    if (in == out)
        return;
    if (in - out > MISFIRE_EDGES)                               // (the ring overrun: the oldest lost)
    {
        m.lost = m.lost + (in - out - MISFIRE_EDGES);
        out = in - MISFIRE_EDGES;
        m.last_valid = false;
    }
    for (; out != in; out++)
    {
        const MisfireEdge &e = misfire_ring.edges[out & (MISFIRE_EDGES - 1)];
        uint32_t sum = e.sum, count = e.count, letter = e.letter;
        if (m.last_valid && ((count - m.last_count) & 0xFFFF) == m.teeth)
        {
            for (uint32_t i = HISTORY - 1; i > 0; i--)
                m.t[i] = m.t[i - 1];
            m.t[0] = sum - m.last_sum;
            m.in_row = up(m.in_row, HISTORY);
            if (m.in_row == HISTORY)
                firing(m.last_letter, now);
        }
        else
        {
            m.in_row = 0;                                       // (a gap: out of step, or a stop)
            m.clean = 0;
            learn_reset();
        }
        m.last_valid = true;
        m.last_sum = sum;
        m.last_count = count;
        m.last_letter = letter & (LETTERS - 1);
    }
    m.out = out;
    own_counts();
}

bool BANK2_CODE(misfire_window)(MisfireWindow *w)
{
    Misfire &m = misfire;
    if (!m.due)
        return false;
    m.due = false;
    w->tested = m.result.tested;                                // (field by field: a struct's copy is a
    w->over = m.result.over;                                    //   memcpy, in flash)
    return true;
}

bool BANK2_CODE(misfire_on)()
{
    return misfire.on;
}

// As the board starts: the work on with format 39's table (u + 210 on: the constants' address, Misfire_Limit's and
// Misfire_Air's ids, the spacing's live copy's address; at the constants Cal_MisfireEdge, Cal_MisfireSettle,
// Cal_MisfireLearn, a spare, then the words Cal_MisfireWindow, Cal_MisfireRate and Cal_MisfireTrend), the spacing
// none till the store loads it. Once: small.
void __attribute__((cold)) BANK2_CODE(misfire_start)(const uint8_t *rom, uint32_t u, uint32_t teeth)
{
    Misfire &m = misfire;
    misfire_rom = rom;
    misfire_ring.edge = 0;                                      // (the bus level's work off till the end)
    m.on = false;
    m.runs = m.timed = m.checked = m.misfires = m.windows = m.learnt = m.lost = 0;
    m.lu = m.limit = 0;
    m.spacing[0] = m.spacing[1] = 0;
    m.air = 0;
    for (uint32_t l = 0; l < LETTERS; l++)
        m.counts[l] = 0;
    window_reset();
    m.cut = 0;
    m.learn_sum[0] = m.learn_sum[1] = 0;
    m.learn_n[0] = m.learn_n[1] = 0;
    m.cached = false;
    m.at_speed = m.at_air = 0;
    m.out = misfire_ring.in;
    m.last_valid = false;
    m.in_row = m.clean = 0;
    m.due = false;
    if (at(0x2004) < MISFIRE_FORMAT || teeth == 0)
        return;
    uint32_t constants = word(u + 210);
    m.limit_id = at(u + 212);
    m.air_id = at(u + 213);
    m.live_at = word(u + 214);
    m.teeth = teeth;
    if (constants == 0 || m.limit_id == 0 || m.air_id == 0)
        return;
    m.per_turn = 2;                                             // (a four: two firings a turn)
    m.edge = at(constants);
    m.settle = at(constants + 1);
    m.learn = at(constants + 2);
    m.window = word(constants + 4);
    m.rate = word(constants + 6);
    m.trend = word(constants + 8);
    if (m.edge == 0 || m.edge > teeth || m.learn == 0 || m.window == 0)
        return;
    m.on = true;
    misfire_ring.k = 0;
    misfire_ring.edge = m.edge;
}

// ---- The store's fourth kind (store.h) ----

// The spacing as the store keeps it: each pair's word, high byte first.
static __force_inline uint32_t spacing_byte(uint32_t i)
{
    uint32_t w = misfire.spacing[i >> 1] & 0xFFFF;
    return (i & 1 ? w : w >> 8) & 0xFF;
}

bool STORE_CODE(misfire_differs)(uint32_t, const uint8_t *kept)
{
    for (uint32_t i = 0; i < MISFIRE_SPACING_BYTES; i++)
        if (spacing_byte(i) != kept[i])
            return true;
    return false;
}

void STORE_CODE(misfire_copy)(uint32_t, uint8_t *out)
{
    for (uint32_t i = 0; i < MISFIRE_SPACING_BYTES; i++)
        out[i] = spacing_byte(i);
}

void STORE_CODE(misfire_restore)(const uint8_t *in)
{
    for (uint32_t p = 0; p < 2; p++)
        misfire.spacing[p] = (int16_t)(in[2 * p] << 8 | in[2 * p + 1]);
}

// L2's (the store's tick, at the PC's clear): the spacing none, the learning from nothing.
void STORE_CODE(misfire_clear)()
{
    misfire.spacing[0] = misfire.spacing[1] = 0;
    learn_reset();
}

// What the spacing means: the CRC-32 of its layout, the teeth a firing and the window's edge tooth; 0 with the work
// off.
uint32_t STORE_CODE(misfire_key)()
{
    const Misfire &m = misfire;
    if (!m.on)
        return 0;
    uint32_t crc = ~0u;
    crc = store_crc(crc, SPACING_LAYOUT);
    crc = store_crc(crc, m.teeth);
    crc = store_crc(crc, m.edge);
    crc = ~crc;
    return crc == 0 ? 1 : crc;
}

uint32_t STORE_CODE(misfire_live)()
{
    return misfire.on ? misfire.live_at : 0;
}

bool misfire_get_parameter(const char *name, char *value, size_t value_size)
{
    const Misfire &m = misfire;
    if (streq(name, "pair_misfire"))                            // (each answer within a packet's 35 characters)
        snprintf(value, value_size, "%u %u %u", (unsigned)m.checked, (unsigned)m.misfires, (unsigned)m.windows);
    else if (streq(name, "pair_spacing"))
        snprintf(value, value_size, "%u %d %d %u", (unsigned)m.learnt, (int)m.spacing[0], (int)m.spacing[1],
                 (unsigned)m.lost);
    else
        return false;
    return true;
}

#endif // FEATURE_MAP_UNIT
