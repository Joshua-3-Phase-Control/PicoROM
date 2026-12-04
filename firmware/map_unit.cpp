// The map unit (FEATURE_MAP_UNIT): the board looks maps up for the 8051, as DME-Sim's MapUnit models
// it (experiments/coproc_maps there; docs/map_unit.md here), and works out tasks for it (format 3:
// rom_lean's slow work, unit_tasks.cpp; experiments/coproc_slow). The board serves the 8051 the
// image's first 8 KiB (addr_mask 0x1fff: the DME ties the socket's A13 high) and keeps its own memory
// after them, which the 8051 never reads: from 2000h the mark ("MAPU", format 2 or 3, the window's
// page, the number of maps and tasks, the index's address, high byte first), the index (by id each
// map's address and its axes, or a task's description's address and 80h + its number) and the maps
// and descriptions. The window is one page of the 8 KiB, which the mark names. The socket has no
// write line, so the 8051 asks by the addresses it reads there, and the unit fills the page with each
// answer:
//
//   window + id   picks map or task id; the byte read is the page as written: by id, its first
//                 input's RAM address
//   window + v    sends v, the next input; the byte read is the address of the input after it, or 0
//   window + any  after a map's last: its value at the inputs sent, rom_lean's Map_Lookup and
//                 Map_Lookup_2D's bit for bit; then the page is as written again
//   window + any  after a task's last: the RAM address of its first output, then its value, then
//                 the next output's address, and so on; after 0 (no more) the page is as written again
//
// map_window (map_unit.pio) pushes A0-A7 of each read of the page once the read is over (shifted up a
// bit), and of each read of page 0 (with a 1 below): 0000h, where the 8051 starts after a reset, puts
// the page as written again and the unit waiting for a pick; the rest go to the snoop (its vectors).
// The 8051's routine reads each answer 8 us or more after it asks (map_bus times the board). The PC
// reads and writes the image as it wrote it: the page is kept for it apart (the shadow), and goes to
// flash as written.

#include "map_unit.h"

#if defined(FEATURE_MAP_UNIT)

#include <stdio.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/structs/io_bank0.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/systick.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/multicore.h"

#include "bus_bench.h"
#include "faults.h"
#include "pair.h"
#include "pio_programs.h"
#include "rom.h"
#include "snoop.h"
#include "store.h"
#include "str_util.h"
#include "system.h"
#include "unit_ram.h"
#include "unit_tasks.h"

extern "C"
{
    extern uint8_t __unit_ram_start__[], __unit_ram_end__[], __unit_ram_source__[];
    extern uint8_t __store_code_start__[], __store_code_end__[], __store_code_source__[];
    extern uint8_t __board_code_start__[], __board_code_end__[], __board_code_source__[];
    extern uint32_t __StackBottom[];
}

static_assert(ROM_SIZE <= 0x20000, "the store's bank and the map unit's are the last two");

static constexpr uint32_t MARK = 0x2000;          // the unit's own memory, after the 8051's 8 KiB
static constexpr uint32_t EIGHT_KIB = 0x1FFF;     // the address mask the unit works with
static constexpr uint32_t PAGE = 0x100;
static constexpr uint32_t TASK = 0x80; // an index entry's kind: a task, its number below (format 3)
static constexpr uint32_t SNOOPED = 0x80; // a task's input the snoop makes, its RAM address below (format 4)
static constexpr uint32_t MOST_SENT = 16; // a task's inputs the 8051 sends, at most
static constexpr uint32_t MAP = ~0u;   // unit.task: a map picked

enum : uint32_t
{
    PICK_DUE,    // waiting for a pick; the page as written
    INPUT_DUE,   // the map's or the task's inputs due
    VALUE_DUE,   // the page holds the map's value
    ADDRESS_DUE, // the page holds the task's next output's RAM address, or 0: none
    OUTPUT_DUE   // the page holds that output's value
};

// Cycles the interrupt took, from its start (map_cycles).
struct Cycles
{
    uint32_t count, most;
    uint64_t sum;
};

struct Unit
{
    uint8_t *rom;
    uint32_t mask;    // the address mask the board serves through, within the 8051's 64 KiB
    volatile bool on; // the image has the mark, and the board serves the 8051 its 8 KiB
    uint32_t window;  // the page's address
    uint32_t phase;
    uint32_t map, axes, sent;
    uint8_t inputs[2];
    volatile uint32_t lookups;
    volatile uint32_t starts; // reads of 0000h, the 8051's start
    volatile uint32_t served; // reads answered (the bus bench waits on it)
    Cycles answers;           // a pick's, a send's before the last, a task's output's
    Cycles values;            // the last send's: the lookup or the task, and the page filled after
    Cycles restores;          // the value's read, the end of a task's outputs, or a start: the page
                              //   as written again
    uint32_t task;            // the task picked (its number), or MAP (after the fields DME-Sim reads)
    uint32_t output;          // the task's next output
    volatile uint32_t tasks;  // tasks worked out
    uint8_t sent_inputs[MOST_SENT]; // the task's inputs the 8051 sends: their RAM addresses (format 4)
};

static Unit unit UNIT_DATA = {};
static uint32_t shadow[PAGE / 4] UNIT_DATA = {}; // the page as the PC wrote it
alignas(4) static uint8_t ram[0x80] UNIT_DATA = {}; // the 8051's RAM bytes a task was sent, and it made
static uint8_t made[0x80] UNIT_DATA = {};        // the RAM bytes the snoop makes (format 4), as of its last

// ceil(2^16 / d): x / d = x * it >> 16, exact below 256. Made as the firmware is built, so the image of
// the unit's bank holds it (DME-Sim runs that image).
struct Reciprocals
{
    uint32_t of[256];
};

static constexpr Reciprocals make_reciprocals()
{
    Reciprocals r = {};
    for (uint32_t d = 1; d < 256; d++)
        r.of[d] = (0x10000 + d - 1) / d;
    return r;
}

static const Reciprocals reciprocals __attribute__((section(".unit_ram.rodata"))) = make_reciprocals();

// ---------------------------------------------------------------------------------------------------
// The lookup, format 2 (format 1's maps): as MapUnit.Lookup and rom_lean's routines make it, from the
// unit's own memory. An axis is 9 bytes: its input's RAM address, an offset, then each of two
// segments' span, step and factor, and the index where the second starts. A one-axis map's values
// follow its axis; a two-axis map's second axis follows the first, then its column count, then the
// values a row at a time.

static __force_inline uint32_t at(uint32_t address)
{
    return unit.rom[address & 0xFFFF];
}

// Even_Axis: the point at or below the input (low byte) and the Q8 fraction to the next (high byte).
static __force_inline uint32_t place(uint32_t axis, uint32_t input)
{
    uint32_t offset = at(axis + 1), x = input >= offset ? input - offset : 0, span = at(axis + 2);
    uint32_t step = at(axis + 3), factor = at(axis + 4), start = 0;
    if (x >= span)
    {
        x -= span;
        uint32_t limit = at(axis + 5);
        if (x > limit)
            x = limit;
        step = at(axis + 6);
        factor = at(axis + 7);
        start = at(axis + 8);
    }
    uint32_t index = x, remainder = 0; // DIV AB by 0 leaves A as it was, and B (0)
    if (step != 0)
    {
        index = x * reciprocals.of[step] >> 16;
        remainder = x - index * step;
    }
    return ((index + start) & 0xFF) | ((remainder * factor) & 0xFF) << 8;
}

// Lerp: from + (to - from) x fraction / 256, rounded to nearest, for either sign.
static __force_inline uint32_t lerp(uint32_t from, uint32_t to, uint32_t fraction)
{
    if (to >= from)
        return (from + (((to - from) * fraction + 0x80) >> 8)) & 0xFF;
    return (from - (((from - to) * fraction + 0x80) >> 8)) & 0xFF;
}

// Map_Cell: the value at base + offset, towards the next (the offset a byte, as A is) by the fraction.
static __force_inline uint32_t cell(uint32_t base, uint32_t offset, uint32_t fraction)
{
    uint32_t value = at(base + offset);
    return fraction == 0 ? value : lerp(value, at(base + ((offset + 1) & 0xFF)), fraction);
}

static __force_inline uint32_t factor_lookup(uint32_t map, uint32_t axes, uint32_t first, uint32_t second)
{
    uint32_t row = place(map, first), row_fraction = row >> 8;
    row &= 0xFF;
    if (axes < 2)
        return cell(map, (row + 9) & 0xFF, row_fraction);
    uint32_t axis = (map + 9) & 0xFFFF;
    uint32_t column = place(axis, second), column_fraction = column >> 8;
    column &= 0xFF;
    uint32_t columns = at(axis + 9);
    uint32_t cells = (axis + row * columns + column) & 0xFFFF; // DPTR: the cell - 10
    uint32_t here = cell(cells, 0x0A, column_fraction);
    if (row_fraction == 0)
        return here;
    return lerp(here, cell(cells, (columns + 0x0A) & 0xFF, column_fraction), row_fraction);
}

// ---------------------------------------------------------------------------------------------------
// The lookup, format 17 on (DME-Sim's docs/Paired_Maps.md): the maps on free axes, as DME-Sim's
// PointMaps.Lookup makes it. An axis is its input's RAM address, its count of points, then the points,
// rising. A one-axis map's values follow its axis; a two-axis map's second axis follows the first,
// then the values a row at a time. The arithmetic is the factory ML3.1's (Map_Axis, Map_Row and
// Interpolate): the highest point at or below the input, then from + (to - from) x distance / width,
// its size rounded half up.

static constexpr uint32_t POINTS = 17; // the format whose maps are on free axes

// The input's place on the axis at axis, searched from the top as the factory's Map_Axis does: the
// index of the highest point at or below it (the first, below them all) in the low byte, its distance
// above that point in the next, and the width to the point after in the third: 0 at either end, which
// takes the end's value.
static __force_inline uint32_t points_place(uint32_t axis, uint32_t input)
{
    uint32_t count = at(axis + 1), k = count;
    while (k > 1 && input < at(axis + 1 + k))
        k--;
    if (k == 0)
        return 0; // no points: as at the first
    uint32_t point = at(axis + 1 + k);
    if (k == count || input < point)
        return k - 1;
    return (k - 1) | (input - point) << 8 | (at(axis + 2 + k) - point) << 16;
}

// from + (to - from) x distance / width at the place, its size rounded half up, for either sign. The
// size is below 2^16, so the reciprocal's quotient is at most one too high.
static __force_inline uint32_t interpolate(uint32_t from, uint32_t to, uint32_t place)
{
    uint32_t width = place >> 16;
    if (width == 0)
        return from;
    uint32_t size = (to >= from ? to - from : from - to) * (place >> 8 & 0xFF);
    uint32_t q = size * reciprocals.of[width] >> 16;
    if (q * width > size)
        q--;
    if (2 * (size - q * width) >= width)
        q++;
    return (to >= from ? from + q : from - q) & 0xFF;
}

// The row whose cells start at cells, at the column's place.
static __force_inline uint32_t points_row(uint32_t cells, uint32_t place)
{
    uint32_t cell_at = (cells + (place & 0xFF)) & 0xFFFF;
    return interpolate(at(cell_at), at(cell_at + 1), place);
}

// Formats 2 to 16: the factor form's lookup, apart, so that format 17's keeps its registers.
static uint32_t UNIT_CODE(factor_map_lookup)(uint32_t map, uint32_t axes, uint32_t first, uint32_t second)
{
    return factor_lookup(map, axes, first, second);
}

// ---------------------------------------------------------------------------------------------------
// Format 18 on (DME-Sim's docs/Paired_Precision.md): 16-bit values and inputs. A map whose index entry
// has 40h beside its axes has its values 16 bits; an axis whose input is 80h or on reads the P28's own
// 16-bit input of that number (80h: the speed in rpm; 81h: the load, step C) and has its points 16
// bits, rising; both high byte first. The arithmetic is format 17's; a division too big for the
// reciprocals goes to the SIO's divider. The 8-bit maps keep format 17's lookup. Format 19: 20h beside
// 40h makes the words signed (the spark's maps, step B).

static constexpr uint32_t WIDE = 18;          // the format with 16-bit values and inputs
static constexpr uint32_t WIDE_VALUES = 0x40; // beside an index entry's axes: the map's values 16 bits
static constexpr uint32_t OWN = 0x80;         // an axis's input from here on: the P28's own, 16 bits
static constexpr uint32_t SIGNED = 19;        // the format with signed 16-bit values (step B: the spark)
static constexpr uint32_t SIGNED_VALUES = 0x20; // beside 40h: the words signed (two's complement)
static constexpr uint32_t AIR = 20;           // the format with the load in g a cylinder (step C)
static constexpr uint32_t FUEL = 21;          // the format with the fuel in 16 bits (step D)
static constexpr uint32_t CYCLES = 22;        // the MAP pulse, its cut and the dead time in cycles (step E)
static constexpr uint32_t TESTED = 23;        // Map_On's stop tests an overflow waiting (step E's fix)
static constexpr uint32_t RETARD = 24;        // the knock retard learnt at each place (pair.cpp's)
static constexpr uint32_t FILM = 25;          // the port films kept at each place (pair.cpp's)
static constexpr uint32_t INVERTED = 26;      // the turn's pulse inverted on the films (pair.cpp's)
static constexpr uint32_t FILL = 27;          // the filling correction on the need's air (pair.cpp's)
static constexpr uint32_t CHAMBER = 28;       // the chamber's warm-up in the films' maps (pair.cpp's)
static constexpr uint32_t HOT_TRIMS = 29;     // the cut's trim and the warm-up by it too (pair.cpp's)
static constexpr uint32_t TRIMS = 30;         // the fuel trims learnt (pair.cpp's)
static constexpr uint32_t FAULTS = 31;        // the fault codes (pair.cpp's and faults.cpp's)
static constexpr uint32_t FULL_SETTLE = 32;   // 1113's settle (faults.cpp's)
static constexpr uint32_t LAMBDA_ACTS = 33;   // the faults act on lambda and the trims (faults.h's)
static constexpr uint32_t STEPPING = 34;      // no fuel in a turn out of step (pair.cpp's)
static constexpr uint32_t SUBSTITUTES = 35;   // the NTCs' substitutes (faults.cpp's, given here)
static constexpr uint32_t IDLE_CONTACT = 36;  // 1112's check and the contact taken open (faults.cpp's)
static constexpr uint32_t MAP_USES = 37;      // the MAP's uses off while 1132 stands, both guards
static constexpr uint32_t AFM_DENSITY = 38;   // speed-density from 1121's first sight
static constexpr uint32_t MISFIRES = 39;      // misfire detection (misfire.cpp's; the newest)

MapUnitOwn map_unit_owns UNIT_DATA = {};

void UNIT_CODE(map_unit_set_own)(uint32_t input, uint32_t value)
{
    map_unit_owns.own[(input - OWN) & (MAP_UNIT_OWNS - 1)] = value & 0xFFFF;
}

uint32_t UNIT_CODE(map_unit_own)(uint32_t input)
{
    return map_unit_owns.own[(input - OWN) & (MAP_UNIT_OWNS - 1)];
}

// x / d (d not 0) and its remainder by the SIO's divider. A level of the unit breaks in on any code of
// the core, the SDK's own divisions among it, so a calculation that was going or not yet read (DIRTY) is
// saved and put back after, as the SDK's interrupt code does (hw_divider_save_state's order); the
// interrupts are held off throughout, so that no level breaks in on this one.
static __force_inline uint32_t divide(uint32_t x, uint32_t d, uint32_t *remainder)
{
    uint32_t ints = save_and_disable_interrupts();
    bool dirty = sio_hw->div_csr & SIO_DIV_CSR_DIRTY_BITS;
    uint32_t saved[4] = {};
    if (dirty)
    {
        saved[0] = sio_hw->div_udividend;
        saved[1] = sio_hw->div_udivisor;
        while (!(sio_hw->div_csr & SIO_DIV_CSR_READY_BITS))
            ;
        saved[2] = sio_hw->div_remainder;
        saved[3] = sio_hw->div_quotient;
    }
    sio_hw->div_udividend = x;
    sio_hw->div_udivisor = d;
    while (!(sio_hw->div_csr & SIO_DIV_CSR_READY_BITS))
        ;
    *remainder = sio_hw->div_remainder;
    uint32_t q = sio_hw->div_quotient;
    if (dirty)
    {
        sio_hw->div_udividend = saved[0];
        sio_hw->div_udivisor = saved[1];
        sio_hw->div_remainder = saved[2];
        sio_hw->div_quotient = saved[3];
    }
    restore_interrupts(ints);
    return q;
}

uint32_t UNIT_CODE(map_unit_divide32)(uint32_t x, uint32_t d)
{
    uint32_t rest;
    return divide(x, d, &rest);
}

// A place on an axis: the index of its point, the distance above it and the width to the next (0 at
// either end: the end's value).
struct Wide
{
    uint32_t index, distance, width;
};

// Point k (from 1) of an axis on the P28's own input: a word, high byte first.
static __force_inline uint32_t own_point(const uint8_t *rom, uint32_t axis, uint32_t k)
{
    uint32_t a = axis + 2 * k;
    return rom[a & 0xFFFF] << 8 | rom[(a + 1) & 0xFFFF];
}

// The input's place on an axis on the P28's own input, its points rising: the highest point at or below
// it, which format 17's search from the top finds, found by halves (4 steps for 16 points).
static __force_inline Wide own_place(uint32_t axis, uint32_t input)
{
    const uint8_t *rom = unit.rom;
    uint32_t count = rom[(axis + 1) & 0xFFFF], low = 0, high = count;  // the point at low at or below the
    while (low < high)                                                  //   input (0: none), those past
    {                                                                   //   high above it
        uint32_t mid = (low + high + 1) >> 1;
        if (own_point(rom, axis, mid) <= input)
            low = mid;
        else
            high = mid - 1;
    }
    if (low == 0)
        return {0, 0, 0};                                               // below the first, or no points
    if (low == count)
        return {count - 1, 0, 0};                                       // at the last or past it
    uint32_t point = own_point(rom, axis, low);
    return {low - 1, input - point, own_point(rom, axis, low + 1) - point};
}

uint32_t UNIT_CODE(map_unit_own_place)(uint32_t axis, uint32_t input, uint32_t *distance, uint32_t *width)
{
    Wide place = own_place(axis, input);
    *distance = place.distance;
    *width = place.width;
    return place.index;
}

// The input's place on the axis at axis: on an 8051 byte, searched from the top as format 17's (on any
// bytes); on the P28's own input, its points rising, by halves.
static __force_inline Wide wide_place(uint32_t axis, uint32_t input)
{
    const uint8_t *rom = unit.rom;
    if (rom[axis & 0xFFFF] & OWN)
        return own_place(axis, input);
    uint32_t count = rom[(axis + 1) & 0xFFFF], k = count, point = 0;
    uint32_t a = axis + 1 + count;                      // point k at axis + 1 + k
    for (; k > 1; k--, a--)
        if (input >= (point = rom[a & 0xFFFF]))
            break;
    if (k == 0)
        return {0, 0, 0};
    if (k == 1)
        point = rom[(axis + 2) & 0xFFFF], a = axis + 2;
    if (k == count || input < point)
        return {k - 1, 0, 0};
    return {k - 1, input - point, rom[(a + 1) & 0xFFFF] - point};
}

// The bytes after the axis at axis: its input, count and points.
static __force_inline uint32_t wide_after(uint32_t axis)
{
    return (axis + 2 + at(axis + 1) * (at(axis) & OWN ? 2 : 1)) & 0xFFFF;
}

// from + (to - from) x distance / width at the place, its size rounded half up, for either sign: by the
// reciprocals where they serve (format 17's), a quotient under 8 by subtraction (neighbouring cells are
// near), else the SIO's divider.
static __force_inline uint32_t wide_interpolate(uint32_t from, uint32_t to, Wide place, uint32_t mask)
{
    if (place.width == 0)
        return from;
    uint32_t size = (to >= from ? to - from : from - to) * place.distance, q, rest;
    if (place.width < 0x100 && size < 0x10000)
    {
        q = size * reciprocals.of[place.width] >> 16; // at most one too high
        if (q * place.width > size)
            q--;
        rest = size - q * place.width;
    }
    else if (size < 8 * place.width)
    {
        for (q = 0, rest = size; rest >= place.width; q++)
            rest -= place.width;
    }
    else
        q = divide(size, place.width, &rest);
    if (2 * rest >= place.width)
        q++;
    return (to >= from ? from + q : from - q) & mask;
}

// The row whose cells (bytes or words) start at cells, at the column's place; the words' top bits
// flipped by flip (8000h for signed words: offset binary, whose unsigned order is the signed order).
static __force_inline uint32_t wide_row(uint32_t cells, Wide place, bool words, uint32_t flip)
{
    const uint8_t *rom = unit.rom;
    if (!words)
    {
        uint32_t a = (cells + place.index) & 0xFFFF, from = rom[a];
        return place.width == 0 ? from : wide_interpolate(from, rom[(a + 1) & 0xFFFF], place, 0xFF);
    }
    uint32_t a = (cells + 2 * place.index) & 0xFFFF, from = (rom[a] << 8 | rom[(a + 1) & 0xFFFF]) ^ flip;
    if (place.width == 0)
        return from;
    return wide_interpolate(from, (rom[(a + 2) & 0xFFFF] << 8 | rom[(a + 3) & 0xFFFF]) ^ flip, place, 0xFFFF);
}

// Format 18's lookup; from format 19 signed words interpolated in offset binary, flipped back at the end.
static uint32_t UNIT_CODE(wide_lookup)(uint32_t map, uint32_t axes, uint32_t first, uint32_t second)
{
    bool words = axes & WIDE_VALUES;
    uint32_t flip = words && (axes & SIGNED_VALUES) ? 0x8000 : 0;
    Wide row = wide_place(map, first);
    uint32_t after = wide_after(map);
    if ((axes & 3) < 2)
        return wide_row(after, row, words, flip) ^ flip;
    uint32_t columns = at(after + 1), width = words ? 2 : 1;
    Wide column = wide_place(after, second);
    uint32_t cells = (wide_after(after) + row.index * columns * width) & 0xFFFF;
    uint32_t here = wide_row(cells, column, words, flip);
    if (row.width == 0)
        return here ^ flip;
    return wide_interpolate(here, wide_row((cells + columns * width) & 0xFFFF, column, words, flip), row,
                            words ? 0xFFFF : 0xFF) ^ flip;
}

// A map needs the wide lookup: its values 16 bits, or an axis on one of the P28's own inputs.
static __force_inline bool wide_map(uint32_t map, uint32_t axes)
{
    return (axes & WIDE_VALUES) || (at(map) & OWN) || ((axes & 3) > 1 && (at(wide_after(map)) & OWN));
}

// Format 17's lookup, and format 18's of a map with neither 16-bit values nor an axis on the P28's own
// input; a function of its own, so that the others don't save the registers it needs.
static uint32_t UNIT_CODE(points_lookup)(uint32_t map, uint32_t axes, uint32_t first, uint32_t second)
{
    uint32_t row = points_place(map, first), after = (map + 2 + at(map + 1)) & 0xFFFF;
    if (axes < 2)
        return points_row(after, row);
    uint32_t columns = at(after + 1), column = points_place(after, second);
    uint32_t cells = (after + 2 + columns + (row & 0xFF) * columns) & 0xFFFF;
    uint32_t here = points_row(cells, column);
    if ((row >> 16) == 0)
        return here;
    return interpolate(here, points_row((cells + columns) & 0xFFFF, column), row);
}

// Format 18: a map on the P28's own input alone (the commonest wide map: one by the speed in rpm), its
// values bytes or words (format 19: signed with 20h, flipped as wide_lookup's).
static uint32_t UNIT_CODE(own_one)(uint32_t map, uint32_t axes, uint32_t input)
{
    Wide row = own_place(map, input);
    uint32_t values = (map + 2 + 2 * at(map + 1)) & 0xFFFF;
    if (!(axes & WIDE_VALUES))
        return wide_row(values, row, false, 0);
    uint32_t flip = axes & SIGNED_VALUES ? 0x8000 : 0;
    return wide_row(values, row, true, flip) ^ flip;
}

// Format 18: a map on an 8051 byte alone, its values words (format 19: signed with 20h).
static uint32_t UNIT_CODE(byte_one)(uint32_t map, uint32_t axes, uint32_t input)
{
    Wide row = wide_place(map, input);
    uint32_t flip = axes & SIGNED_VALUES ? 0x8000 : 0;
    return wide_row((map + 2 + at(map + 1)) & 0xFFFF, row, true, flip) ^ flip;
}

// Format 18's lookup of a map whose inputs are known: one on one axis (the P28's own input, its values
// bytes or words; an 8051 byte, words), another wide one, or format 17's.
static __force_inline uint32_t wide_or_points(uint32_t map, uint32_t axes, uint32_t first, uint32_t second, bool wide)
{
    if (!wide)
        return points_lookup(map, axes, first, second);
    if ((axes & 3) < 2)
        return at(map) & OWN ? own_one(map, axes, first) : byte_one(map, axes, first);
    return wide_lookup(map, axes, first, second);
}

// The value of the map at map at its inputs, by the image's format.
static uint32_t UNIT_CODE(map_unit_lookup)(uint32_t map, uint32_t axes, uint32_t first, uint32_t second)
{
    uint32_t format = at(MARK + 4);
    if (format < POINTS)
        return factor_map_lookup(map, axes, first, second);
    if (format < SIGNED || !(axes & WIDE_VALUES))
        axes &= ~SIGNED_VALUES;                                 // (signed: format 19's words alone)
    return wide_or_points(map, axes, first, second, format >= WIDE && wide_map(map, axes));
}

// A map's second axis's first byte (its input): after the first's 9 bytes, or (format 17) after the
// first's count and points (format 18: words, its input the P28's own).
static __force_inline uint32_t second_axis(uint32_t map)
{
    if (at(MARK + 4) < POINTS)
        return (map + 9) & 0xFFFF;
    if (at(MARK + 4) < WIDE)
        return (map + 2 + at(map + 1)) & 0xFFFF;
    return wide_after(map);
}

// A map's entry in the index, by id.
static __force_inline uint32_t entry_of(uint32_t id)
{
    return (at(MARK + 7) << 8 | at(MARK + 8)) + 3 * id;
}

uint32_t UNIT_CODE(unit_map_value)(uint32_t id, const uint8_t *bytes, const uint32_t *own)
{
    uint32_t entry = entry_of(id), map = at(entry) << 8 | at(entry + 1), axes = at(entry + 2), input = at(map);
    if (at(MARK + 4) < WIDE)
        return map_unit_lookup(map, axes, bytes[input & 0x7F], (axes & 3) > 1 ? bytes[at(second_axis(map)) & 0x7F] : 0);
    if (at(MARK + 4) < SIGNED || !(axes & WIDE_VALUES))
        axes &= ~SIGNED_VALUES;
    uint32_t first = input & OWN ? own[(input - OWN) & (MAP_UNIT_OWNS - 1)] & 0xFFFF : bytes[input & 0x7F]; // format 18
    if ((axes & 3) < 2)                                                                 //   inputs and the
        return wide_or_points(map, axes, first, 0, (axes & WIDE_VALUES) || (input & OWN)); // lookup, once
    uint32_t next = at(wide_after(map));
    uint32_t second = next & OWN ? own[(next - OWN) & (MAP_UNIT_OWNS - 1)] & 0xFFFF : bytes[next & 0x7F];
    return wide_or_points(map, axes, first, second, (axes & WIDE_VALUES) || ((input | next) & OWN));
}

// Format 28: a cell of two maps blended, the first's word toward the second's by w (1/16384).
static __force_inline uint32_t blend_cell(uint32_t cold, uint32_t hot, int32_t w)
{
    const uint8_t *rom = unit.rom;
    int32_t from = rom[cold & 0xFFFF] << 8 | rom[(cold + 1) & 0xFFFF];
    int32_t to = rom[hot & 0xFFFF] << 8 | rom[(hot + 1) & 0xFFFF];
    return (uint32_t)(from + ((to - from) * w >> 14));
}

// A row of the blended cells at the column's place (wide_row's, unsigned words).
static __force_inline uint32_t blend_row(uint32_t cold, uint32_t hot, Wide place, int32_t w)
{
    uint32_t a = 2 * place.index, from = blend_cell(cold + a, hot + a, w);
    if (place.width == 0)
        return from;
    return wide_interpolate(from, blend_cell(cold + a + 2, hot + a + 2, w), place, 0xFFFF);
}

// Format 28: two maps on the same two axes with unsigned words (map_unit_same_axes), each cell the first's
// blended toward the second's by w (1/16384), looked up as wide_lookup looks a map up: the places once, the
// cells blended, then interpolated.
uint32_t BANK2_CODE(map_unit_blend)(uint32_t id, uint32_t other, int32_t w, const uint8_t *bytes,
                                    const uint32_t *own)
{
    uint32_t entry = entry_of(id), cold = at(entry) << 8 | at(entry + 1), input = at(cold);
    uint32_t hot = at(entry_of(other)) << 8 | at(entry_of(other) + 1);
    uint32_t first = input & OWN ? own[(input - OWN) & (MAP_UNIT_OWNS - 1)] & 0xFFFF : bytes[input & 0x7F];
    uint32_t after = wide_after(cold), next = at(after), columns = at(after + 1);
    uint32_t second = next & OWN ? own[(next - OWN) & (MAP_UNIT_OWNS - 1)] & 0xFFFF : bytes[next & 0x7F];
    Wide row = wide_place(cold, first), column = wide_place(after, second);
    uint32_t cells = (wide_after(after) - cold + 2 * row.index * columns) & 0xFFFF; // from each map's start
    uint32_t here = blend_row(cold + cells, hot + cells, column, w);
    if (row.width == 0)
        return here;
    return wide_interpolate(here, blend_row(cold + cells + 2 * columns, hot + cells + 2 * columns, column, w), row,
                            0xFFFF);
}

// A map's place in the image, by id.
static __force_inline uint32_t map_of(uint32_t id)
{
    uint32_t entry = entry_of(id);
    return at(entry) << 8 | at(entry + 1);
}

// Four of map_unit_blend's at once (film_values': the films' four maps and their hot twins, all on the same two
// axes, as the board's start checked): the inputs, their places and the cells' offset found once from the
// first map, then each pair's cells blended and interpolated as map_unit_blend does. The inputs are the tick's
// copy and an own value only L2 writes, so one read of each is what each blend would read.
void BANK2_CODE(map_unit_blend_four)(const uint32_t *ids, const uint32_t *others, int32_t w, const uint8_t *bytes,
                                     const uint32_t *own, uint32_t *values)
{
    uint32_t cold = map_of(ids[0]), input = at(cold);
    uint32_t first = input & OWN ? own[(input - OWN) & (MAP_UNIT_OWNS - 1)] & 0xFFFF : bytes[input & 0x7F];
    uint32_t after = wide_after(cold), next = at(after), columns = at(after + 1);
    uint32_t second = next & OWN ? own[(next - OWN) & (MAP_UNIT_OWNS - 1)] & 0xFFFF : bytes[next & 0x7F];
    Wide row = wide_place(cold, first), column = wide_place(after, second);
    uint32_t cells = (wide_after(after) - cold + 2 * row.index * columns) & 0xFFFF; // from each map's start
    for (uint32_t k = 0; k < 4; k++)
    {
        uint32_t c = map_of(ids[k]), h = map_of(others[k]);
        uint32_t here = blend_row(c + cells, h + cells, column, w);
        values[k] = row.width == 0 ? here
                                   : wide_interpolate(here, blend_row(c + cells + 2 * columns, h + cells + 2 * columns,
                                                                      column, w), row, 0xFFFF);
    }
}

// Format 28: whether maps id and other can be blended: both two axes and unsigned words, their axes' bytes alike.
bool __attribute__((cold)) BANK2_CODE(map_unit_same_axes)(uint32_t id, uint32_t other)
{
    uint32_t count = at(MARK + 6);
    if (at(MARK + 4) < WIDE || id >= count || other >= count)
        return false;
    uint32_t a = entry_of(id), b = entry_of(other), axes = at(a + 2);
    if (axes != (WIDE_VALUES | 2) || at(b + 2) != axes)
        return false;
    uint32_t cold = at(a) << 8 | at(a + 1), hot = at(b) << 8 | at(b + 1);
    for (uint32_t k = 0, n = wide_after(wide_after(cold)) - cold; k < n; k++)
        if (at(cold + k) != at(hot + k))
            return false;
    return true;
}

// ---------------------------------------------------------------------------------------------------
// The window: the interrupt and the page.

// The 256 bytes at p set to the word's, 16 at a store: about 105 cycles (single stores, as GCC
// unrolls them, take about 256).
__attribute__((naked, noinline, section(".unit_ram.text.fill_page"))) static void fill_page(uint32_t *p,
                                                                                          uint32_t word)
{
    // Divided syntax, as GCC's inline assembly here is (rom.cpp's too): sub and mov set the flags.
    __asm volatile("push {r4, r5}                 \n\t"
                   "mov r2, r1                    \n\t"
                   "mov r3, r1                    \n\t"
                   "mov r4, r1                    \n\t"
                   "mov r5, r1                    \n\t"
                   "mov r1, #4                    \n\t"
                   "1:                            \n\t"
                   "stmia r0!, {r2, r3, r4, r5}   \n\t"
                   "stmia r0!, {r2, r3, r4, r5}   \n\t"
                   "stmia r0!, {r2, r3, r4, r5}   \n\t"
                   "stmia r0!, {r2, r3, r4, r5}   \n\t"
                   "sub r1, #1                    \n\t"
                   "bne 1b                        \n\t"
                   "pop {r4, r5}                  \n\t"
                   "bx lr                         \n\t");
}

// The 256 bytes at to set to those at from, 16 at a load and a store.
__attribute__((naked, noinline, section(".unit_ram.text.copy_page"))) static void copy_page(uint32_t *to,
                                                                                          const uint32_t *from)
{
    __asm volatile("push {r4, r5, r6}             \n\t"
                   "mov r2, #8                    \n\t"
                   "1:                            \n\t"
                   "ldmia r1!, {r3, r4, r5, r6}   \n\t"
                   "stmia r0!, {r3, r4, r5, r6}   \n\t"
                   "ldmia r1!, {r3, r4, r5, r6}   \n\t"
                   "stmia r0!, {r3, r4, r5, r6}   \n\t"
                   "sub r2, #1                    \n\t"
                   "bne 1b                        \n\t"
                   "pop {r4, r5, r6}              \n\t"
                   "bx lr                         \n\t");
}

static __force_inline uint32_t *live_page()
{
    return (uint32_t *)(unit.rom + unit.window);
}

static __force_inline void fill(uint32_t value)
{
    fill_page(live_page(), value * 0x01010101u);
}

// The page as written, the unit waiting for a pick.
static __force_inline void as_written()
{
    copy_page(live_page(), shadow);
    unit.phase = PICK_DUE;
}

// The RAM address of the picked map's or task's input k (from 1) that the 8051 sends, or 0 past its last.
// A map's are its axes' first bytes; a task's, those of its description's (after their count) that the
// snoop doesn't make (pick lists them).
static __force_inline uint32_t input_address(uint32_t k)
{
    if (k > unit.axes)
        return 0;
    if (unit.task == MAP)
        return at(k == 1 ? unit.map : second_axis(unit.map));
    return unit.sent_inputs[k - 1];
}

// The RAM address of the picked task's output j (from 0), or 0 past its last: the description lists
// them, after their count, after the inputs.
static __force_inline uint32_t output_address(uint32_t j)
{
    uint32_t outputs = unit.map + 1 + at(unit.map);
    return j < at(outputs) ? at(outputs + 1 + j) : 0;
}

// Format 4: a RAM byte of the 8051's that the snoop makes from the ADC's results, as its table in the
// unit's memory says (from the mark's ninth byte, its address): a count, then for each its RAM address,
// its channel, the way (LAST: the last result; AVERAGE: the last two, rom_lean's Ring_Average; MAPPED:
// the last complemented, through the map whose id follows, as Main_Slow linearises a temperature) and
// that map's id. 0 before the channel's first result, or for a byte the table doesn't name. Made as
// each result comes (map_unit_adc, from the snoop's interrupt), so that a task only copies it.
enum : uint32_t
{
    LAST,
    AVERAGE,
    MAPPED
};

static uint32_t UNIT_CODE(snooped)(uint32_t address)
{
    if (at(MARK + 4) < 4)
        return 0;
    uint32_t table = at(MARK + 9) << 8 | at(MARK + 10);
    for (uint32_t i = 0, n = at(table); i < n; i++)
    {
        uint32_t entry = table + 1 + 4 * i;
        if (at(entry) != address)
            continue;
        uint32_t channel = at(entry + 1), way = at(entry + 2);
        if (snoop_results(channel) == 0)
            return 0;
        uint32_t last = snoop_result(channel, 0);
        if (way == AVERAGE)
            return (last + snoop_result(channel, 1) + 1) >> 1;
        if (way != MAPPED)
            return last;
        uint32_t found = entry_of(at(entry + 3)); // the map's index entry
        return map_unit_lookup(at(found) << 8 | at(found + 1), 1, ~last & 0xFF, 0);
    }
    return 0;
}

static __force_inline void pick(uint32_t id)
{
    if (id >= at(MARK + 6))
        return; // nothing by that id: still waiting for a pick
    uint32_t entry = entry_of(id), kind = at(entry + 2);
    unit.map = at(entry) << 8 | at(entry + 1);
    unit.task = kind & TASK ? kind & ~TASK : MAP;
    unit.axes = unit.task == MAP ? kind : 0; // the inputs the 8051 sends
    for (uint32_t k = 1, n = unit.task == MAP ? 0 : at(unit.map); k <= n && unit.axes < MOST_SENT; k++)
        if (!(at(unit.map + k) & SNOOPED))
            unit.sent_inputs[unit.axes++] = at(unit.map + k);
    unit.sent = 0;
    unit.phase = INPUT_DUE;
    fill(input_address(2)); // the second input's address, or none
}

// The input sent; true when it was the last, and the page holds the map's value or the task's first
// output's address.
static __force_inline bool send(uint32_t input)
{
    if (unit.task == MAP)
        unit.inputs[unit.sent] = input;
    else
        ram[input_address(unit.sent + 1) & 0x7F] = input;
    unit.sent++;
    if (unit.sent < unit.axes)
    {
        fill(input_address(unit.sent + 2)); // the input's after the next, or none
        return false;
    }
    if (unit.task == MAP)
    {
        fill(map_unit_lookup(unit.map, unit.axes, unit.inputs[0], unit.inputs[1]));
        unit.phase = VALUE_DUE;
        unit.lookups++;
        return true;
    }
    for (uint32_t k = 1, n = at(unit.map); k <= n; k++) // the inputs the snoop makes
    {
        uint32_t address = at(unit.map + k);
        if (address & SNOOPED)
            ram[address & 0x7F] = made[address & 0x7F];
    }
    unit_task(unit.task, unit.map, unit.rom, ram);
    unit.tasks++;
    unit.output = 0;
    unit.phase = ADDRESS_DUE;
    fill(output_address(0));
    return true;
}

// A read of a task's output's address (0: the end) or of its value: the page holds what comes next.
static __force_inline Cycles *output()
{
    if (unit.phase == OUTPUT_DUE)
    {
        unit.output++;
        unit.phase = ADDRESS_DUE;
        fill(output_address(unit.output));
        return &unit.answers;
    }
    uint32_t address = output_address(unit.output);
    if (address == 0)
    {
        as_written();
        return &unit.restores;
    }
    unit.phase = OUTPUT_DUE;
    fill(ram[address & 0x7F]);
    return &unit.answers;
}

static __force_inline void note(Cycles *cycles, uint32_t taken)
{
    cycles->count++;
    cycles->sum += taken;
    if (taken > cycles->most)
        cycles->most = taken;
}

// The unit's part of a read: a read of the window, or of 0000h (the 8051's start), its word as pushed;
// start, when the interrupt took it (SysTick).
static void UNIT_CODE(unit_read)(uint32_t word, uint32_t start)
{
    uint32_t read = word >> 1;
    Cycles *cycles = nullptr;
    if (word & 1) // 0000h
    {
        unit.starts++;
        if (unit.phase != PICK_DUE)
        {
            as_written();
            cycles = &unit.restores;
        }
    }
    else if (!unit.on)
        return; // a window's read pushed before the unit went off
    else if (unit.phase == PICK_DUE)
    {
        pick(read);
        cycles = &unit.answers;
    }
    else if (unit.phase == INPUT_DUE)
        cycles = send(read) ? &unit.values : &unit.answers;
    else if (unit.phase != VALUE_DUE)
        cycles = output();
    else
    {
        as_written(); // the value read
        cycles = &unit.restores;
    }
    unit.served++;
    if (cycles != nullptr)
        note(cycles, since(start));
}

// Above USB and the timers (priority 0): a lookup waits for nothing but the one before it. Most words
// are page 0's reads, the snoop's alone (its vectors: about eight a tooth), so they take the short
// way, and the unit's part has a function of its own.
static void UNIT_CODE(map_unit_irq)()
{
    while (!(MAP_UNIT_PIO->fstat & (1u << (PIO_FSTAT_RXEMPTY_LSB + MAP_UNIT_SM))))
    {
        uint32_t start = systick_hw->cvr;
        uint32_t word = MAP_UNIT_PIO->rxf[MAP_UNIT_SM];
        if (word & 1) // page 0
        {
            snoop_page_read(word >> 1);
            if (word != 1)
                continue; // the snoop's alone
        }
        unit_read(word, start);
    }
    pair_after(); // the next tooth's vector, from the latest tooth (format 6)
}

uint32_t UNIT_CODE(map_unit_ram)(uint32_t address)
{
    return ram[address & 0x7F];
}

void UNIT_CODE(map_unit_ram_write)(uint32_t address, uint32_t value)
{
    ram[address & 0x7F] = value;
}

void UNIT_CODE(map_unit_ram_clear)(uint32_t from, uint32_t to)
{
    for (uint32_t a = from; a <= to && a < 0x80; a++)
        ram[a] = 0;
}

uint32_t *UNIT_CODE(map_unit_ram_words)()
{
    return (uint32_t *)ram;
}

void UNIT_CODE(map_unit_snooped_over)(uint8_t *bytes)
{
    if (at(MARK + 4) < 4)
        return;
    uint32_t table = at(MARK + 9) << 8 | at(MARK + 10);
    for (uint32_t i = 0, n = at(table); i < n; i++)
    {
        uint32_t address = at(table + 1 + 4 * i) & 0x7F;
        bytes[address] = made[address];
    }
}

uint32_t UNIT_CODE(map_unit_divide)(uint32_t x, uint32_t d)
{
    return (x & 0xFF) * reciprocals.of[d & 0xFF] >> 16;
}

uint32_t UNIT_CODE(map_unit_task_at)(uint32_t task)
{
    for (uint32_t id = 0, n = at(MARK + 6); id < n; id++)
    {
        uint32_t entry = entry_of(id);
        if (at(entry + 2) == (TASK | task))
            return at(entry) << 8 | at(entry + 1);
    }
    return 0;
}

// Format 35: an NTC's code past the checks' limits (IN2 the intake air, IN3 the coolant) never reaches the control:
// L2's substitute in place of the byte the snoop made from it, at once.
static void UNIT_CODE(substitute)(uint32_t channel)
{
    uint32_t code = snoop_result(channel, 0);
    if (code < fault_substitutes.open && code > fault_substitutes.shorted)
        return;
    if (channel == 3)
        made[fault_substitutes.coolant_at & 0x7F] = fault_substitutes.coolant;
    else
        made[fault_substitutes.air_at & 0x7F] = fault_substitutes.air;
}

void UNIT_CODE(map_unit_adc)(uint32_t channel)
{
    if (!unit.on || at(MARK + 4) < 4)
        return;
    uint32_t table = at(MARK + 9) << 8 | at(MARK + 10);
    for (uint32_t i = 0, n = at(table); i < n; i++)
    {
        uint32_t entry = table + 1 + 4 * i;
        if (at(entry + 1) == channel)
            made[at(entry) & 0x7F] = snooped(at(entry) & 0x7F);
    }
    if (channel - 2 < 2 && fault_substitutes.on)                // format 35: IN2, IN3 (the NTCs)
        substitute(channel);
}

// map_window runs from init, so page 0's reads reach the snoop whether the unit is on or not; the
// window's are pushed while y holds its page (1 to 1Fh: set's 5 bits), none while it holds ~0.
static void window_start()
{
    pio_sm_exec(MAP_UNIT_PIO, MAP_UNIT_SM, pio_encode_set(pio_y, unit.window >> 8));
}

// The page as written first, the interrupt held off meanwhile (a window's read pushed before is
// dropped once the unit is off).
static void window_stop()
{
    irq_set_enabled(PIO1_IRQ_0, false);
    pio_sm_exec(MAP_UNIT_PIO, MAP_UNIT_SM, pio_encode_mov_not(pio_y, pio_null));
    memcpy(unit.rom + unit.window, shadow, PAGE);
    irq_set_enabled(PIO1_IRQ_0, true);
}

// The window's page from the mark (1 to 1Fh), or 0: the image unmarked, or the board serving more
// than the 8051's 8 KiB (in a DME, A13 high would then take the 8051 to the unit's memory).
static uint32_t UNIT_CODE(marked_page)()
{
    const uint8_t *m = unit.rom + MARK;
    if (unit.mask != EIGHT_KIB || m[0] != 'M' || m[1] != 'A' || m[2] != 'P' || m[3] != 'U' || m[4] < 2
        || m[4] > MISFIRES)
        return 0;
    return m[5] < 0x20 ? m[5] : 0;
}

// The unit on at the page, waiting for a pick: its state alone (turn_on starts the window's PIO).
static void UNIT_CODE(state_on)(uint32_t page)
{
    unit.window = page << 8;
    copy_page(shadow, (const uint32_t *)(unit.rom + unit.window));
    unit.phase = PICK_DUE;
    unit.on = true;
}

static void turn_on(uint32_t page)
{
    state_on(page);
    window_start();
}

static void turn_off()
{
    window_stop();
    unit.on = false;
}

// After the image or the mask changed: on with the mark and the 8 KiB served, off without.
static void refresh()
{
    uint32_t page = marked_page();
    if (unit.on && page != unit.window >> 8)
        turn_off();
    if (page != 0 && !unit.on)
        turn_on(page);
}

// The main stack below this call painted, so map_stack can say how much of it was never used.
static constexpr uint32_t PAINT = 0x5A5A5A5A;

static void paint_stack()
{
    uint32_t *sp;
    __asm volatile("mov %0, sp" : "=r"(sp));
    for (uint32_t *p = __StackBottom; p < sp - 16; p++)
        *p = PAINT;
}

static uint32_t stack_unused()
{
    uint32_t bytes = 0;
    for (uint32_t *p = __StackBottom; *p == PAINT && bytes < PICO_STACK_SIZE; p++)
        bytes += 4;
    return bytes;
}

// The unit's state as the board starts it: on, waiting for a pick, if the image has the mark and the
// board serves the 8051 its 8 KiB. It touches no hardware, so DME-Sim starts the unit with it too.
void UNIT_CODE(map_unit_start)(uint8_t *rom, uint32_t addr_mask)
{
    unit.rom = rom;
    unit.mask = addr_mask & 0xFFFF;
    uint32_t page = marked_page();
    if (page != 0)
        state_on(page);
    pair_start(page != 0 ? rom : nullptr);
    store_start();                                     // what the store keeps, after the knock work's start
}

void map_unit_init(uint8_t *rom, uint32_t addr_mask)
{
    paint_stack();
    memcpy(__unit_ram_start__, __unit_ram_source__, __unit_ram_end__ - __unit_ram_start__);
    memcpy(__store_code_start__, __store_code_source__, __store_code_end__ - __store_code_start__); // bank 2's
    memcpy(__board_code_start__, __board_code_source__, __board_code_end__ - __board_code_start__); // and these
    store_board_start();                               // the flash's JEDEC ID, before the 8051 is served
    unit.rom = rom;
    unit.mask = addr_mask & 0xFFFF;
    systick_start(); // core 0's, for map_cycles
    if (!prg_map_window.valid())
        return;
    PRG_LOCAL(prg_map_window, p, sm, offset, cfg);
    sm_config_set_in_pins(&cfg, BASE_OE_PIN);
    sm_config_set_in_shift(&cfg, false, false, 32); // ISR left: the tag below A0-A7
    sm_config_set_fifo_join(&cfg, PIO_FIFO_JOIN_RX);
    pio_sm_init(p, sm, offset, &cfg);
    pio_sm_exec(p, sm, pio_encode_mov_not(pio_y, pio_null)); // no window till the unit is on
    irq_set_exclusive_handler(PIO1_IRQ_0, map_unit_irq);
    irq_set_priority(PIO1_IRQ_0, 0);
    pio_set_irq0_source_enabled(p, (pio_interrupt_source_t)(pis_sm0_rx_fifo_not_empty + sm), true);
    irq_set_enabled(PIO1_IRQ_0, true);
    // The levels (pair.cpp; DME-Sim's docs/Paired_Levels.md), pended by the bus level: L1, the engine's
    // events (format 9's pipeline), at 80h with nothing else; L2, the tick (format 11), at C0h, with the
    // interrupts whose code runs from flash (USB's, the comms window's on PIO0, the SDK's alarm pool's
    // for sleep_ms: PICO_TIME_DEFAULT_ALARM_POOL_HARDWARE_ALARM_NUM, 3), which then never hold up L1.
    irq_set_exclusive_handler(SPARE_IRQ_0, pair_control);
    irq_set_priority(SPARE_IRQ_0, PICO_DEFAULT_IRQ_PRIORITY);
    irq_set_enabled(SPARE_IRQ_0, true);
    irq_set_exclusive_handler(SPARE_IRQ_1, pair_tick);
    irq_set_priority(SPARE_IRQ_1, PICO_LOWEST_IRQ_PRIORITY);
    irq_set_enabled(SPARE_IRQ_1, true);
    irq_set_priority(USBCTRL_IRQ, PICO_LOWEST_IRQ_PRIORITY);
    irq_set_priority(PIO0_IRQ_0, PICO_LOWEST_IRQ_PRIORITY);
    irq_set_priority(TIMER_IRQ_3, PICO_LOWEST_IRQ_PRIORITY);
    pio_sm_set_enabled(p, sm, true);
    map_unit_start(rom, addr_mask);
    if (unit.on)
        window_start();
}

void map_unit_set_mask(uint32_t addr_mask)
{
    unit.mask = addr_mask & 0xFFFF;
    refresh();
}

// While the unit is on, the PC's bytes for its page go to the shadow; the 8051 sees them once the page
// is as written again (after the next lookup, or the 8051's start).
void map_unit_write(uint32_t offset, const uint8_t *data, uint32_t size)
{
    uint8_t *page = (uint8_t *)shadow;
    for (uint32_t i = 0; i < size; i++)
    {
        uint32_t address = offset + i;
        if (unit.on && address - unit.window < PAGE)
            page[address - unit.window] = data[i];
        else
            unit.rom[address] = data[i];
    }
    refresh();
}

void map_unit_read(uint32_t offset, uint8_t *into, uint32_t size)
{
    const uint8_t *page = (const uint8_t *)shadow;
    for (uint32_t i = 0; i < size; i++)
    {
        uint32_t address = offset + i;
        into[i] = unit.on && address - unit.window < PAGE ? page[address - unit.window] : unit.rom[address];
    }
}

void map_unit_hide()
{
    if (unit.on)
        window_stop();
}

void map_unit_show()
{
    if (!unit.on)
        return;
    unit.on = false;
    turn_on(unit.window >> 8);
}

// ---------------------------------------------------------------------------------------------------
// The benches. map_bench: every input of a map looked up, each timed, with core 1 serving the 8051's
// ROM as in the car. map_bus: core 1 plays the 8051 instead (bus_bench.h), reading the window as
// coproc_maps' routine does, while core 0 answers and serves USB as it would in the car; the ROM's
// bank goes unread meanwhile, though core 1 reads it every 7 cycles in the car. Times are in cycles
// of the system clock.

static constexpr uint32_t GAP = 4 * MACHINE_CYCLE;                      // a read to the next, at least
static constexpr uint32_t TASK_GAP = 6 * MACHINE_CYCLE;                 // a task's last input to its first
                                                                        //   output (coproc_slow's Co_Task)
static constexpr uint32_t PAUSE = 10 * MACHINE_CYCLE;                   // from a lookup to the next
static constexpr uint32_t LOST = 50 * CYCLES_PER_US;                    // no answer by then: lost

enum : uint32_t
{
    BUS_IDLE,
    BUS_RUNNING,
    BUS_ENDED // core 1 has finished; bench_update gives the board back
};

enum : uint32_t
{
    ANSWER, // a pick's, a send's before the last, a task's output's
    VALUE,  // the last send's: the lookup or the task
    RESTORE // the value's read, a task's last, or a start: the page as written again
};

struct Times
{
    uint32_t count, sum, most; // from the end of the read to the unit's answer
};

struct Bus
{
    volatile uint32_t state;
    uint32_t want;
    volatile uint32_t done;
    uint32_t wrong, late, lost;
    Times times[3]; // by kind
};

static Bus bus UNIT_DATA = {};
static char bench_text[40] UNIT_DATA = {};
static char lookup_text[40] UNIT_DATA = {};
struct TaskBench
{
    volatile uint32_t state; // as the bus bench's
    uint32_t task, description;
    uint32_t crc, least, sum, most, cases;
};

static TaskBench task_bench UNIT_DATA = {};
static uint8_t bench_ram[0x80] UNIT_DATA = {}; // the 8051's RAM bytes for map_task's runs
static uint8_t bus_ram[0x80] = {};             // core 1's for the bus bench's tasks

static __force_inline uint32_t crc32_byte(uint32_t crc, uint32_t byte)
{
    crc ^= byte;
    for (uint32_t k = 0; k < 8; k++)
        crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
    return crc;
}

static __force_inline uint32_t xorshift(uint32_t seed)
{
    seed ^= seed << 13;
    seed ^= seed >> 17;
    return seed ^ seed << 5;
}

// Every input of the map, the second inner on two axes: the values' CRC-32, as DME-Sim makes it from
// MapUnit.Lookup, and each lookup's cycles with the interrupts held off, less the clock's own reads.
static void UNIT_CODE(bench_map)(uint32_t map, uint32_t axes, uint32_t *crc, uint32_t *least, uint32_t *sum,
                                 uint32_t *most)
{
    systick_start();
    uint32_t t = systick_hw->cvr, empty = since(t);
    *crc = 0xFFFFFFFF;
    *least = 0xFFFFFFFF;
    *sum = 0;
    *most = 0;
    for (uint32_t first = 0; first < 256; first++)
        for (uint32_t second = 0; second < (axes > 1 ? 256u : 1u); second++)
        {
            uint32_t ints = save_and_disable_interrupts();
            uint32_t start = systick_hw->cvr;
            uint32_t value = map_unit_lookup(map, axes, first, second);
            uint32_t cycles = since(start) - empty;
            restore_interrupts(ints);
            *crc = crc32_byte(*crc, value);
            *sum += cycles;
            if (cycles < *least)
                *least = cycles;
            if (cycles > *most)
                *most = cycles;
        }
    *crc = ~*crc;
}

// One of map_task's runs, from the inputs in bench_ram: timed as bench_map times a lookup, its outputs
// into the CRC.
static __force_inline void bench_run(uint32_t task, uint32_t description, uint32_t outputs, uint32_t empty,
                                     uint32_t *crc, uint32_t *least, uint32_t *sum, uint32_t *most)
{
    uint32_t ints = save_and_disable_interrupts();
    uint32_t start = systick_hw->cvr;
    unit_task(task, description, unit.rom, bench_ram);
    uint32_t cycles = since(start) - empty;
    restore_interrupts(ints);
    for (uint32_t j = 0; j < at(outputs); j++)
        *crc = crc32_byte(*crc, bench_ram[at(outputs + 1 + j) & 0x7F]);
    *sum += cycles;
    if (cycles < *least)
        *least = cycles;
    if (cycles > *most)
        *most = cycles;
}

static constexpr uint32_t INPUTS = 16;         // a task's inputs, at most
static constexpr uint32_t CASES = 1u << 18;    // a task's exhaustive cases, at most; beyond, as many at random
static constexpr uint32_t SEED = 0x2545F491;   // the random cases' (UnitTasks.Seed)

// A random case's byte from xorshift's: its low byte, or with bit 8 set one of the edges (00h, 01h,
// 40h, 7Fh, 80h, 81h, FEh, FFh) by bits 9-11, so that a byte one value takes a path on (Fuel_Time's
// Handover 80h) comes often (UnitTasks.RandomByte).
static __force_inline uint32_t random_byte(uint32_t seed)
{
    if (!(seed & 0x100))
        return seed & 0xFF;
    uint32_t k = seed >> 9 & 7;
    return (k < 4 ? 0x7F400100u >> 8 * k : 0xFFFE8180u >> 8 * (k - 4)) & 0xFF;
}

// The task at each case of its inputs as DME-Sim's UnitTasks.Cases takes them: every value of each
// input byte, the last fastest, a byte of bits (20h-2Fh) 00h and FFh; then each of its bits alone (the
// other inputs 80h) over the first other input's range. More than CASES of those: CASES cases at
// random instead, each input in turn picked from xorshift's next. The outputs' CRC-32, and the cases.
static void UNIT_CODE(bench_task)(uint32_t task, uint32_t description, uint32_t *crc, uint32_t *least, uint32_t *sum,
                                  uint32_t *most, uint32_t *cases)
{
    uint32_t n = at(description), outputs = description + 1 + n, address[INPUTS], count[INPUTS], place[INPUTS] = {};
    uint32_t flags = INPUTS, other = INPUTS, product = 1;
    if (n > INPUTS)
        n = INPUTS; // (none has more)
    for (uint32_t i = 0; i < n; i++)
    {
        address[i] = at(description + 1 + i) & 0x7F;
        bool bits = address[i] >= 0x20 && address[i] < 0x30;
        count[i] = bits ? 2 : 256;
        if (bits && flags == INPUTS)
            flags = i;
        if (!bits && other == INPUTS)
            other = i;
        if (product <= CASES)
            product *= count[i]; // past CASES it stays past it
    }
    systick_start();
    uint32_t t = systick_hw->cvr, empty = since(t);
    *crc = 0xFFFFFFFF;
    *least = 0xFFFFFFFF;
    *sum = 0;
    *most = 0;
    *cases = 0;
    if (product + (flags < INPUTS && other < INPUTS ? 8 * 256 : 0) > CASES)
    {
        uint32_t seed = SEED;
        for (*cases = 0; *cases < CASES; ++*cases)
        {
            for (uint32_t i = 0; i < n; i++)
            {
                seed = xorshift(seed);
                bench_ram[address[i]] = random_byte(seed);
            }
            bench_run(task, description, outputs, empty, crc, least, sum, most);
        }
        *crc = ~*crc;
        return;
    }
    for (;;)
    {
        for (uint32_t i = 0; i < n; i++)
            bench_ram[address[i]] = count[i] == 2 ? (place[i] ? 0xFF : 0x00) : place[i];
        bench_run(task, description, outputs, empty, crc, least, sum, most);
        ++*cases;
        uint32_t i = n;
        while (i > 0 && ++place[i - 1] == count[i - 1])
            place[--i] = 0;
        if (i == 0)
            break;
    }
    if (flags < INPUTS && other < INPUTS)
        for (uint32_t bit = 0; bit < 8; bit++)
            for (uint32_t v = 0; v < 256; v++)
            {
                for (uint32_t i = 0; i < n; i++)
                    bench_ram[address[i]] = 0x80;
                bench_ram[address[flags]] = 1u << bit;
                bench_ram[address[other]] = v;
                bench_run(task, description, outputs, empty, crc, least, sum, most);
                ++*cases;
            }
    *crc = ~*crc;
}

// A read wait after the one that started at after: checked against what the 8051 should read, then
// the unit's answer timed from the read's end, late if not in place due after the read's start (the
// next read's). Returns when the read started.
static uint32_t BOARD_CODE(bus_step)(uint32_t after, uint32_t wait, uint32_t address, uint32_t expect,
                                     uint32_t kind, uint32_t due)
{
    while (since(after) < wait)
    {
    }
    uint32_t served = unit.served, value, end;
    uint32_t start = bench_read(address, unit.rom, unit.mask, &value, &end);
    if (value != expect)
        bus.wrong++;
    while (unit.served == served && since(end) < LOST)
        __asm volatile("nop\n nop\n nop\n nop\n nop\n nop"); // gently: served is in the unit's bank
    uint32_t cycles = since(end);
    if (unit.served == served)
    {
        bus.lost++;
        return start;
    }
    if (cycles > due - READ_CYCLES)
        bus.late++; // after the next read would have begun
    Times *times = &bus.times[kind];
    times->count++;
    times->sum += cycles;
    if (cycles > times->most)
        times->most = cycles;
    return start;
}

// A task as coproc_slow's Co_Task asks for it, its inputs at random: each output checked against the
// task worked out here (core 1's own RAM bytes). The first output read 6 machine cycles after the last
// send, the rest 4 or more apart. Returns when the last read started.
static uint32_t BOARD_CODE(bus_task)(uint32_t t, uint32_t window, uint32_t id, uint32_t task, uint32_t description,
                                     uint32_t *seed)
{
    uint32_t n = at(description), outputs = description + 1 + n, sent[INPUTS];
    if (n > INPUTS)
        n = INPUTS; // (none has more)
    for (uint32_t k = 0; k < n; k++)
    {
        *seed = xorshift(*seed);
        sent[k] = *seed & 0xFF;
        bus_ram[at(description + 1 + k) & 0x7F] = sent[k];
    }
    unit_task(task, description, unit.rom, bus_ram); // its outputs here (one may be an input's byte)
    t = bus_step(t, PAUSE, window + id, at(description + 1), ANSWER, GAP);
    for (uint32_t k = 1; k <= n; k++) // send k: the byte read is input k + 1's address, or 0
        t = bus_step(t, GAP, window + sent[k - 1], k < n ? at(description + 1 + k) : 0, k < n ? ANSWER : VALUE,
                     k < n ? GAP : TASK_GAP);
    uint32_t wait = TASK_GAP;
    for (uint32_t j = 0; j < at(outputs); j++)
    {
        uint32_t address = at(outputs + 1 + j) & 0x7F;
        t = bus_step(t, wait, window, address, ANSWER, GAP);
        t = bus_step(t, GAP, window + address, bus_ram[address], ANSWER, GAP);
        wait = GAP;
    }
    return bus_step(t, wait, window, 0, RESTORE, PAUSE); // the 0 after the last output: the page as written
}

// Core 1: each map and task in turn at random inputs, as coproc_maps' Map_Lookup and coproc_slow's
// Co_Task read them. One lookup in 64 is broken off after its pick (and, one time in two, an input) by
// a read of 0000h, as the 8051's start after a reset would; the lookup after it must be right. In bank
// 2 with what it calls, so that it runs on through the store's erases (bus_bench.h).
static void BOARD_CODE(bus_run)()
{
    systick_start();
    uint32_t count = at(MARK + 6), index = at(MARK + 7) << 8 | at(MARK + 8), window = unit.window;
    uint32_t seed = 0x2545F491, id = 0, t = systick_hw->cvr;
    for (uint32_t n = 0; n < bus.want; n++)
    {
        uint32_t entry = index + 3 * id;
        uint32_t map = at(entry) << 8 | at(entry + 1), axes = at(entry + 2);
        if (axes & TASK)
            t = bus_task(t, window, id, axes & ~TASK, map, &seed);
        else
        {
            seed = xorshift(seed);
            uint32_t first = seed & 0xFF, second = seed >> 8 & 0xFF;
            uint32_t next = axes > 1 ? at(second_axis(map)) : 0; // the answer to the first input
            if ((n & 63) == 63)
            {
                t = bus_step(t, PAUSE, window + id, at(map), ANSWER, GAP);
                if (seed & 0x10000)
                    t = bus_step(t, GAP, window + (second ^ 0x5A), next, axes > 1 ? ANSWER : VALUE, GAP);
                t = bus_step(t, GAP, 0, at(0), RESTORE, PAUSE);
            }
            uint32_t value = map_unit_lookup(map, axes, first, second);
            t = bus_step(t, PAUSE, window + id, at(map), ANSWER, GAP);
            t = bus_step(t, GAP, window + first, next, axes > 1 ? ANSWER : VALUE, GAP);
            if (axes > 1)
                t = bus_step(t, GAP, window + second, 0, VALUE, GAP);
            t = bus_step(t, GAP, window, value, RESTORE, PAUSE);
        }
        bus.done = n + 1;
        if (++id == count)
            id = 0;
    }
    bus.state = BUS_ENDED;
    bench_finished();
}

// map_task's bench, on core 1 as the bus bench is (a task's cases can take longer than a parameter's
// answer may: 0.8 s for task 4's), the board serving no 8051 meanwhile.
static void task_run()
{
    TaskBench &b = task_bench;
    bench_task(b.task, b.description, &b.crc, &b.least, &b.sum, &b.most, &b.cases);
    b.state = BUS_ENDED;
    bench_finished();
}

static bool task_start(uint32_t id)
{
    bench_update(); // a run over, the board not yet given back: given back now
    if (!unit.on || bench_running() || id >= at(MARK + 6))
        return false;
    uint32_t entry = entry_of(id), kind = at(entry + 2);
    if (!(kind & TASK))
        return false; // a map's id
    task_bench.task = kind & ~TASK;
    task_bench.description = at(entry) << 8 | at(entry + 1);
    task_bench.state = BUS_RUNNING;
    if (bench_launch(task_run, false)) // from flash: the store's writes wait for it
        return true;
    task_bench.state = BUS_IDLE;
    return false;
}

static bool bus_start(uint32_t want)
{
    bench_update(); // a run over, the board not yet given back: given back now
    if (!unit.on || bench_running() || want == 0)
        return false;
    memset(&bus, 0, sizeof(bus));
    bus.want = want;
    bus.state = BUS_RUNNING;
    if (bench_launch(bus_run, true))
        return true;
    bus.state = BUS_IDLE;
    return false;
}

void map_unit_update()
{
    bench_update();
    if (!bench_lets_flash())
        return;     // map_task's bench runs flash code on core 1: the store's erases and programs wait
    store_update(); // a record L2 posted, or the next sector erased ahead (docs/Paired_Fuel_Learning.md)
    store_bench_update(); // store_bench's next erase or program, after the store's own
}

// map_probe: one read made from core 0, as the bus bench makes them: what the pins read during it,
// where map_window was during and after it, and the reads the unit answered.
static char probe_text[40] UNIT_DATA = {};

static void probe(uint32_t address)
{
    bench_take();
    busy_wait_us_32(2); // map_window back at its start, whatever the pins said before
    uint32_t served = unit.served, before = pio_sm_get_pc(MAP_UNIT_PIO, MAP_UNIT_SM);
    bench_address(address);
    bench_oe(true);
    busy_wait_us_32(2);
    uint32_t pins = sio_hw->gpio_in, during = pio_sm_get_pc(MAP_UNIT_PIO, MAP_UNIT_SM);
    bench_oe(false);
    busy_wait_us_32(20);
    uint32_t after = pio_sm_get_pc(MAP_UNIT_PIO, MAP_UNIT_SM);
    bench_give();
    snprintf(probe_text, sizeof(probe_text), "pins %08x pc %u %u %u served %u", (unsigned)pins, (unsigned)before,
             (unsigned)during, (unsigned)after, (unsigned)(unit.served - served));
}

// ---------------------------------------------------------------------------------------------------
// Parameters: map_unit (its state), map_counts (lookups made and starts seen), map_lookup
// (id,first[,second]: one lookup, timed), map_bench (id: every input of the map), map_bus (n: n
// lookups through the window, core 1 the 8051; its answer comes as it runs), map_bus_cycles (their
// times by kind, mean and most: cycles from the read's end), map_cycles (the interrupt's own by kind,
// from its start, for every read answered since start, the 8051's in a car's included) and map_stack
// (how much of the main stack has never been used since start). The kinds: a pick or a send before
// the last; the last send (the lookup); the page as written again (the value's read, or a start). An
// answer is 35 characters at most (a packet's payload).

// Up to three numbers, separated by commas.
static uint32_t numbers(const char *text, uint32_t *values)
{
    uint32_t n = 0;
    while (n < 3)
    {
        values[n++] = strtoul(text);
        text = strchr(text, ',');
        if (text == nullptr)
            break;
        text++;
    }
    return n;
}

static bool map_of(uint32_t id, uint32_t *map, uint32_t *axes)
{
    if (!unit.on || id >= at(MARK + 6))
        return false;
    uint32_t entry = entry_of(id);
    *map = at(entry) << 8 | at(entry + 1);
    *axes = at(entry + 2);
    return !(*axes & TASK); // a map's
}

static uint32_t mean(uint64_t sum, uint32_t count)
{
    return count ? (uint32_t)(sum / count) : 0;
}

bool map_unit_set_parameter(const char *name, const char *value)
{
    if (store_set_parameter(name, value))
        return true;                                    // store_clear
    uint32_t args[3] = {}, map, axes;
    uint32_t n = numbers(value, args);
    if (streq(name, "map_lookup"))
    {
        if (n < 2 || !map_of(args[0], &map, &axes))
            return false;
        systick_start();
        uint32_t ints = save_and_disable_interrupts();
        uint32_t start = systick_hw->cvr;
        uint32_t result = map_unit_lookup(map, axes, args[1] & 0xFF, args[2] & 0xFF);
        uint32_t cycles = since(start);
        restore_interrupts(ints);
        snprintf(lookup_text, sizeof(lookup_text), "value %u, %u cycles", (unsigned)result, (unsigned)cycles);
        return true;
    }
    if (streq(name, "map_bench"))
    {
        if (!map_of(args[0], &map, &axes))
            return false;
        uint32_t crc, least, sum, most;
        bench_map(map, axes, &crc, &least, &sum, &most);
        uint32_t count = axes > 1 ? 65536 : 256;
        snprintf(bench_text, sizeof(bench_text), "crc %08x cycles %u %u %u", (unsigned)crc, (unsigned)least,
                 (unsigned)((sum + count / 2) / count), (unsigned)most);
        return true;
    }
    if (streq(name, "map_task"))
        return task_start(args[0]);
    if (streq(name, "map_bus"))
        return bus_start(args[0]);
    if (streq(name, "map_probe"))
    {
        if (!unit.on || bench_running())
            return false;
        probe(args[0]);
        return true;
    }
    return false;
}

bool map_unit_get_parameter(const char *name, char *value, size_t value_size)
{
    if (pair_get_parameter(name, value, value_size))
        return true;                                    // the levels' counts (pair_events, pair_tick, pair_map, pair_slow)
    if (store_get_parameter(name, value, value_size))
        return true;                                    // store, store_flash, store_clear
    if (streq(name, "map_unit"))
    {
        if (!unit.on)
            strcpyz(value, value_size, "off");
        else
        {
            uint32_t count = at(MARK + 6), maps = 0;
            while (maps < count && !(at(entry_of(maps) + 2) & TASK))
                maps++; // the tasks come after the maps
            snprintf(value, value_size, "%u maps, %u tasks, window %04x", (unsigned)maps, (unsigned)(count - maps),
                     (unsigned)unit.window);
        }
        return true;
    }
    if (streq(name, "map_counts"))
    {
        snprintf(value, value_size, "%u lookups %u starts", (unsigned)unit.lookups, (unsigned)unit.starts);
        return true;
    }
    if (streq(name, "map_lookup"))
    {
        strcpyz(value, value_size, lookup_text[0] ? lookup_text : "none");
        return true;
    }
    if (streq(name, "map_bench"))
    {
        strcpyz(value, value_size, bench_text[0] ? bench_text : "none");
        return true;
    }
    if (streq(name, "map_task"))
    {
        const TaskBench &b = task_bench;
        if (b.state == BUS_IDLE)
            strcpyz(value, value_size, "none");
        else if (b.state != BUS_ENDED)
            strcpyz(value, value_size, "running");
        else
            snprintf(value, value_size, "crc %08x cycles %u %u %u", (unsigned)b.crc, (unsigned)b.least,
                     (unsigned)((b.sum + b.cases / 2) / b.cases), (unsigned)b.most);
        return true;
    }
    if (streq(name, "map_bus"))
    {
        if (bus.state == BUS_IDLE)
            strcpyz(value, value_size, "none");
        else if (bus.state != BUS_ENDED)
            snprintf(value, value_size, "running %u of %u", (unsigned)bus.done, (unsigned)bus.want);
        else
            snprintf(value, value_size, "%u done %u wrong %u late %u lost", (unsigned)bus.done, (unsigned)bus.wrong,
                     (unsigned)bus.late, (unsigned)bus.lost);
        return true;
    }
    if (streq(name, "map_probe"))
    {
        strcpyz(value, value_size, probe_text[0] ? probe_text : "none");
        return true;
    }
    if (streq(name, "map_cycles"))
    {
        uint32_t ints = save_and_disable_interrupts(); // the interrupt's sums, whole
        Cycles answers = unit.answers, values = unit.values, restores = unit.restores;
        restore_interrupts(ints);
        snprintf(value, value_size, "%u %u %u %u %u %u", (unsigned)mean(answers.sum, answers.count),
                 (unsigned)answers.most, (unsigned)mean(values.sum, values.count), (unsigned)values.most,
                 (unsigned)mean(restores.sum, restores.count), (unsigned)restores.most);
        return true;
    }
    if (streq(name, "map_stack"))
    {
        snprintf(value, value_size, "%u of %u bytes never used", (unsigned)stack_unused(), (unsigned)PICO_STACK_SIZE);
        return true;
    }
    if (streq(name, "map_bus_cycles"))
    {
        if (bus.state != BUS_ENDED)
        {
            strcpyz(value, value_size, "none");
            return true;
        }
        const Times *t = bus.times;
        snprintf(value, value_size, "%u %u %u %u %u %u", (unsigned)mean(t[0].sum, t[0].count), (unsigned)t[0].most,
                 (unsigned)mean(t[1].sum, t[1].count), (unsigned)t[1].most, (unsigned)mean(t[2].sum, t[2].count),
                 (unsigned)t[2].most);
        return true;
    }
    return false;
}

#endif // FEATURE_MAP_UNIT
