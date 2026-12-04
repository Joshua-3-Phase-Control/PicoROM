#if !defined(MISFIRE_H)
#define MISFIRE_H 1

#include <stddef.h>
#include <stdint.h>

// Misfire detection (FEATURE_MAP_UNIT, format 39; DME-Sim's docs/Paired_Misfires.md): a misfire leaves its firing's
// work out, so the crank turns its next 180 degrees more slowly. The bus level (pair.cpp's tooth, after its own
// work, which keeps its time) sums the stamps of four teeth from each firing's window edge (Cal_MisfireEdge, 60
// degrees after its TDC) into a ring with its place's letter, and counts each tooth's slip; L2 (misfire.cpp, bank 2,
// from faults_tick) times each firing's window from one edge to the next and checks it: LU = (T_n - T_n-1 - (T_n -
// T_n-4) / 4) / T_n, less its pair's spacing (the ring's error learnt in the overrun cut), over Misfire_Limit by
// speed x the air of a firing. Each place's misfires are counted (own values 9Bh and 9Ch, the log's Misfire A to D)
// and, in windows of Cal_MisfireWindow revolutions, give the fault codes 1171 to 1173 (faults.cpp). Nothing acts on
// them. The spacing is the store's fourth kind.
#if defined(FEATURE_MAP_UNIT)

static constexpr uint32_t MISFIRE_FORMAT = 39;
static constexpr uint32_t MISFIRE_EDGES = 8;  // the ring of edges (a power of 2: 3 ticks' at 7,000 rpm)

// An edge: the sum of its four teeth's stamps (us, wrapping), the count of the last of them (the bus level's
// teeth: consecutive edges are a firing's teeth apart), its firing's letter (0 to 3: A to D).
struct MisfireEdge
{
    uint32_t sum;
    uint16_t count;
    uint8_t letter;
    uint8_t spare;
};

// The bus level's part: the edge under way and the ring it writes (in bank 2, which L2 reads; bank 3 has no
// room), and its slips: a tooth in step whose period is over 1.5 times the one before or under half of it (a
// tooth lost or one too many, or a stamp held back: the windows across it may span other teeth than their
// counts say, which the reference's tie can leave in step). The edge's tooth is set as the board starts (0: the
// work off).
struct MisfireRing
{
    uint8_t edge;      // the window's first tooth in its firing (pair.cpp's tif, 1 on; 0: off)
    uint8_t k;         // the edge under way: its teeth summed so far (0: none)
    uint8_t letter;    // ... its firing's letter
    uint8_t spare;
    uint32_t sum;      // ... the stamps so far
    volatile uint32_t in; // edges written
    MisfireEdge edges[MISFIRE_EDGES];
    volatile uint32_t slips; // teeth out of their period (in step, the work on or off)
    uint32_t period;         // the last tooth's period (us)
};

extern MisfireRing misfire_ring;

// What L2's tick tells the check (faults_tick's view): the firings may be checked (the faults' 2 s after the
// 8051's start, running, in step, no slip, cut or turn left out; the check adds Misfire_Air), the overrun cut is
// on (the spacing learnt), or the 8051 started (a new drive: the window from nothing); the edges written as the
// tick's counts were taken (those since are the next tick's: a slip after them can't be in their windows).
struct MisfireNow
{
    bool check, overrun, started;
    uint32_t edges;
    uint32_t speed, air;           // the P28's own 80h (rpm) and 81h (0.1 mg)
    const uint8_t *bytes;          // the tick's copy, for the maps' inputs
};

// A window's end: tested (at least half its firings checked), and the places whose misfires were over the rate,
// a bit a letter (A bit 0 to D bit 3).
struct MisfireWindow
{
    bool tested;
    uint8_t over;
};

// As the board starts (pair_start): the work on with a format 39 image and its table (rom the image; u the pair
// table's format 31 part, its format 39 places from u + 210: the constants' address, the limit's and Misfire_Air's
// map ids, the live copy's address; teeth a firing's teeth).
void misfire_start(const uint8_t *rom, uint32_t u, uint32_t teeth);

// Whether the work is on (a format 39 image, its table found).
bool misfire_on();

// L2 once a tick (faults_tick, on a tick not run again): the edges since the last tick, each firing's LU, its
// check or the spacing's learning, the counts and the window.
void misfire_tick(const MisfireNow &now);

// The window's end since the last call (true once a window).
bool misfire_window(MisfireWindow *w);

// The store's fourth kind (store.h): the spacing, each pair's word.
static constexpr uint32_t MISFIRE_SPACING_BYTES = 4;
bool misfire_differs(uint32_t part, const uint8_t *kept);
void misfire_copy(uint32_t part, uint8_t *out);
void misfire_restore(const uint8_t *in);
void misfire_clear();
uint32_t misfire_key();
uint32_t misfire_live();   // the live copy's address in the image (0: none)

// pair_misfire: the firings checked, the misfires, the windows ended; pair_spacing: the spacings learnt, each pair's
// spacing (1/65536: A and D's, B and C's), the edges lost. (Misfire A to D are the log's.)
bool misfire_get_parameter(const char *name, char *value, size_t value_size);

#endif // FEATURE_MAP_UNIT
#endif // MISFIRE_H
