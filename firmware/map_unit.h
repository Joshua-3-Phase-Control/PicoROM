#if !defined(MAP_UNIT_H)
#define MAP_UNIT_H 1

#include <stddef.h>
#include <stdint.h>

// The map unit (FEATURE_MAP_UNIT): the board looks maps up for the 8051 (map_unit.cpp,
// docs/map_unit.md). Without the feature these do nothing, and the PC reads and writes the image
// as before.
#if defined(FEATURE_MAP_UNIT)

// After the image is loaded from flash, with the address mask the board serves through.
void map_unit_init(uint8_t *rom, uint32_t addr_mask);
void map_unit_set_mask(uint32_t addr_mask);

// The unit's state as the board starts it, without the hardware: map_unit_init calls it, and
// DME-Sim's emulated core runs it to start the unit as the board does.
void map_unit_start(uint8_t *rom, uint32_t addr_mask);

// The PC's writes and reads of the image: the unit's page holds its answers, and the PC sees the
// image as it wrote it there.
void map_unit_write(uint32_t offset, const uint8_t *data, uint32_t size);
void map_unit_read(uint32_t offset, uint8_t *into, uint32_t size);

// Around a commit: the image as the PC wrote it goes to flash.
void map_unit_hide();
void map_unit_show();

bool map_unit_set_parameter(const char *name, const char *value);
bool map_unit_get_parameter(const char *name, char *value, size_t value_size);
extern const char *const map_unit_parameter_names[];

// From the main loop: ends a bus bench that has finished.
void map_unit_update();

// From the snoop's interrupt: an ADC result on the channel, which the bytes the unit makes from it
// take (format 4).
void map_unit_adc(uint32_t channel);

// The 8051's RAM byte at address as the unit has it: sent with a task, or a task's output (pair.cpp
// takes the advance and the charge's time so).
uint32_t map_unit_ram(uint32_t address);

// Format 8: a RAM byte the unit keeps for the 8051 changed (pair.cpp's counts at its marks), and the
// bytes from..to cleared (as the 8051's Power_Up clears its own).
void map_unit_ram_write(uint32_t address, uint32_t value);
void map_unit_ram_clear(uint32_t from, uint32_t to);

// Format 9 (pair.cpp's pipeline): the unit's copy of the 8051's RAM as 32 words (its bytes 00h-7Fh),
// which the pipeline's level takes and gives back with the interrupts held off; the bytes the snoop
// makes put over a copy of it (as a task's snooped inputs are); a task's description by its number
// (0: the image has none).
uint32_t *map_unit_ram_words();
void map_unit_snooped_over(uint8_t *bytes);
uint32_t map_unit_task_at(uint32_t task);

// Format 18: the P28's own 16-bit values, which axes from 80h on read: set by the code that makes them, read by any.
// Format 19 (step B) adds the spark's, in 1/64 tooth, signed; format 21 (step D) the fuel's enrichments, 8000h a whole
// fuel; format 24 the knock retard's four (pair.cpp's, in 1/64 tooth); format 25 the port films' four (pair.cpp's,
// injector cycles); format 26 the films' term; format 27 the manifold's take; format 28 the chamber's warm-up; format
// 30 the fuel trims' factor in use; format 31 the faults present now; format 39 the misfires at each place, a byte
// each. MAP_UNIT_OWNS (a power of 2) words each, the first MAP_UNIT_USED copied by the levels; the knock retards, the
// films, the term, the take, the chamber, the trims' factor, the faults and the misfires after them, which L2 alone
// writes (no copy: the plans at the bus level, the slow work's task 1 and the log's frame read them as they are).
void map_unit_set_own(uint32_t input, uint32_t value);
uint32_t map_unit_own(uint32_t input);
static constexpr uint32_t MAP_UNIT_OWNS = 32;
static constexpr uint32_t MAP_UNIT_USED = 12;
static constexpr uint32_t MAP_UNIT_SPEED = 0x80;       // the speed in rpm
static constexpr uint32_t MAP_UNIT_LOAD = 0x81;        // format 20: the air of a firing, 0.1 mg (its filter's
                                                       //   fraction in bits 16 to 23: read its 16 bits)
static constexpr uint32_t MAP_UNIT_IDLE_TARGET = 0x82; // the idle target in rpm (task 17's, task 14 reads it)
static constexpr uint32_t MAP_UNIT_IGN_SLOW = 0x83;    // the advance's slow sum (the slow work's)
static constexpr uint32_t MAP_UNIT_HANDOVER = 0x84;    // the advance's sum (task 6's, task 11 takes it)
static constexpr uint32_t MAP_UNIT_ADVANCE = 0x85;     // the advance (task 11's)
static constexpr uint32_t MAP_UNIT_ADVANCE_DYN = 0x86; // its adjustment (the idle spark, the dynamic spark)
static constexpr uint32_t MAP_UNIT_ADV_PLAN = 0x87;    // the plans' advance: the two summed
static constexpr uint32_t MAP_UNIT_WARM_UP = 0x88;     // format 21: the warm-up enrichment (the slow work's)
static constexpr uint32_t MAP_UNIT_WARM_WEIGHT = 0x89; // its weight by speed and air (the tick's)
static constexpr uint32_t MAP_UNIT_AFTER_START = 0x8A; // the after-start enrichment (the tick's)
static constexpr uint32_t MAP_UNIT_ACCEL = 0x8B;       // the acceleration enrichment (the tick's)
static constexpr uint32_t MAP_UNIT_RETARD = 0x8C;      // format 24: the knock retard applied at places A to D,
                                                       //   8Ch to 8Fh (L2's, 1/64 tooth)
static constexpr uint32_t MAP_UNIT_FILM = 0x90;        // format 25: the port film at places A to D, 90h to 93h
                                                       //   (L2's, injector cycles, at most FFFFh)
static constexpr uint32_t MAP_UNIT_TERM = 0x94;        // format 26: the films' term, R at 94h (cycles) and F at
                                                       //   95h (1/8192; 0 with no term), L2's
static constexpr uint32_t MAP_UNIT_FILL = 0x96;        // format 27: the manifold's take of a firing (0.1 mg),
                                                       //   L2's
static constexpr uint32_t MAP_UNIT_CHAMBER = 0x97;     // format 28: the chamber's warm-up (1/65536: 0 soaked,
                                                       //   FFFFh hot), L2's
static constexpr uint32_t MAP_UNIT_TRIM = 0x98;        // format 30: the fuel trims' factor in use (8000h x 1.0;
                                                       //   0: none, before format 30), L2's, which task 1 takes
static constexpr uint32_t MAP_UNIT_FAULTS = 0x99;      // format 31: the faults present now, a bit a check by its
                                                       //   id (faults.h): 99h bits 0-15, 9Ah 16 on (L2's, the log's)
static constexpr uint32_t MAP_UNIT_MISFIRE = 0x9B;     // format 39: the misfires at places A to D, a byte each
                                                       //   wrapping at 256, 9Bh A and B, 9Ch C and D (misfire.cpp's,
                                                       //   L2's: the log's Misfire A to D at B6h to B9h)

// The own values, and L2's and L1's copies of them (pair.cpp's: taken with a level's copy of the RAM,
// given back at its commit), so that a task reads them as fast as its RAM's bytes.
struct MapUnitOwn
{
    uint32_t own[MAP_UNIT_OWNS];
    const uint8_t *tick_ram, *work_ram; // the tick's copy of the RAM and an L1 job's, whose tasks read ...
    uint32_t tick[MAP_UNIT_OWNS], work[MAP_UNIT_OWNS]; // ... these copies of the values
};
extern MapUnitOwn map_unit_owns;

// The own values as a task working on ram has them: on a level's copy, that level's; else the unit's.
static inline uint32_t *map_unit_owns_on(const uint8_t *ram)
{
    return ram == map_unit_owns.tick_ram ? map_unit_owns.tick
           : ram == map_unit_owns.work_ram ? map_unit_owns.work : map_unit_owns.own;
}

// The own value input (80h on) as a task working on ram has it.
static inline uint32_t map_unit_own_on(uint32_t input, const uint8_t *ram)
{
    return map_unit_owns_on(ram)[(input - MAP_UNIT_SPEED) & (MAP_UNIT_OWNS - 1)];
}

// x / d (d not 0) by the SIO's divider, its state as it was for any code it broke in on.
uint32_t map_unit_divide32(uint32_t x, uint32_t d);

// Format 24 (pair.cpp's knock retard): the input's place on an axis on one of the P28's own inputs (its
// points words, rising), as the maps find it: the index of the point at or below it, the distance above it
// and the width to the next point (both 0 below the first point, or at the last or past it).
uint32_t map_unit_own_place(uint32_t axis, uint32_t input, uint32_t *distance, uint32_t *width);

// x / d for x and d below 256 (d not 0), as the 8051's DIV AB: by the unit's reciprocals (the bank has
// no divider).
uint32_t map_unit_divide(uint32_t x, uint32_t d);

#else

static inline void map_unit_hide() {}
static inline void map_unit_show() {}

#endif

#endif // MAP_UNIT_H
