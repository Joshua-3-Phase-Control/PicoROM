# The map unit

A build of the fork's firmware (2.0-map, with 2.0-window's comms window) in which the board looks
maps up for the DME's 8051: DME-Sim's map unit prototype (its `experiments/coproc_maps` and
`MapUnit`) on an RP2040. The 8051 keeps a byte a map; the maps, and the lookups, are the board's.
Nothing on the DME changes: the 8051 asks through one page of its 8 KiB. The builds hold the snoop
too (`docs/snoop.md`): what the board learns of the 8051 from the socket alone.

## Builds

| Build               | Board                   | Serves  | Note                         |
|---------------------|-------------------------|---------|------------------------------|
| P28_27C512_70ns_MAP | P28, in the DME socket  | 64 KiB  | Run on a P28 by USB alone    |
| POG_27C020_70ns_MAP | POG, 32 pins            | 128 KiB | To try it on a 32-pin board  |

The unit's code and data live in the last 64 KiB SRAM bank, and what the store keeps, with the
store's code and the benches' 8051 part, in the one before it (format 24's knock retard maps), so
the POG build serves two (three before). Both keep the image where the stock builds keep it in
flash: a board keeps its image and settings when its build changes. The store's eight sectors lie
just below the image (the P28's at 1E7000h, the POG's at 1B7000h), and store_bench's sector below
them (1E6000h, 1B6000h); a UF2 load keeps them too. `firmware/load_uf2.ps1` loads a build on
Windows with no driver to install: it
sends the board to its boot mode through its reset interface, as picotool does, and copies the UF2
to the RPI-RP2 drive.

```
powershell -ExecutionPolicy Bypass -File firmware/load_uf2.ps1 -Board dme `
    -Uf2 build/PicoROM-POG_27C020_70ns_MAP-2_0-map.uf2
```

## Using it

1. Write an image whose first 8 KiB is the 8051's and whose second holds the unit's mark, index and
   maps (DME-Sim's `tools/coproc_maps/make_coproc.py` makes rom_lean's), and set `addr_mask` to
   `0x1fff`, as for any 2764 image: the DME ties the socket's A13-A15 high (951digit.pdf), so the
   8051 reads only the first 8 KiB and the rest is the board's own. The unit is on while the mark
   is there and the mask is 0x1fff. The paired core (format 6 on) starts with the board alone
   (`pair_start` in `map_unit_init`): written over USB, such an image turns the map unit on, not
   the paired core, so commit it and restart the board.
2. The 8051 asks by the addresses it reads in the window, a page of its 8 KiB that the mark names,
   the socket having no write line. The unit fills the page with each answer:

| Read          | Asks                         | The byte read                                  |
|---------------|------------------------------|------------------------------------------------|
| window + id   | for map id                   | the page as written: its first input's address |
| window + v    | v, the map's next input      | the next input's RAM address, or 0             |
| window + any  | after the last: the value    | as rom_lean's Map_Lookup or Map_Lookup_2D      |
| 0000h         | nothing: the 8051's start    | the image's (the page as written again after)  |

After the value the page is as written again, and the unit waits for a pick. The mark, at 2000h:
"MAPU", format 2, the window's page (1 to 1Fh), the number of maps and the index's address, high
byte first. The index holds 3 bytes a map: its address (high, low) and its axes. An answer is
ready a few microseconds after the read that asks; DME-Sim's routine reads each 4 machine cycles
(8 us) or more after.

### Tasks (format 3)

Format 3 adds tasks: work the board does for the 8051, rom_lean's main loop a stage at a time
(DME-Sim's `experiments/coproc_slow` to `coproc_load`; `unit_tasks.cpp`). A task's index entry is
its description's address and 80h + its number. The 8051 picks it and sends its inputs as a map's.
After the last input, each read gives what comes next:

| After                    | The byte read                                        |
|--------------------------|------------------------------------------------------|
| the last input           | the RAM address of the task's first output (0: none) |
| an output's address      | that output's value                                  |
| an output's value        | the next output's address, or 0                      |
| 0                        | (the page is as written again)                       |

A description is the input count and the inputs' RAM addresses, the output count and the outputs'
addresses, then the task's data: the maps it looks up (by id), the tables and constants it reads in
the 8051's 8 KiB, the 8051 bits it tests. The board keeps the 8051's RAM bytes sent, the task reads
them as rom_lean's routine reads its RAM, and puts its outputs there. DME-Sim checks each task
against rom_lean's routine at every input, running this firmware's own unit bank.

| Task | rom_lean's routine | Outputs                             |
|------|--------------------|-------------------------------------|
| 0    | Slow_WarmUp        | WarmUp                              |
| 1    | Slow_Fuel          | FuelFactorL, FuelFactorH, FuelShift |
| 2    | Main_Ign           | IgnSlow, MapGainNow                 |
| 3    | Slow_Charge's sum  | ChargeL, ChargeH                    |
| 4    | Ign_Advance        | Handover: the maps summed           |
| 5    | Ign_Offset's start | Handover: the target                |
| 6    | Fuel_Time          | InjTimeH:L; the dead time           |
| 7    | Load_Tick_Run      | LoadHi, LoadMid: the load, filtered |
| 8    | (format 6)         | none: pair.cpp takes the advance    |
| 9    | Fuel_Maps to       | InjTimeH:L, DeadNow, its flags;     |
|      | Fuel_Mode (fmt 7)  | TH0's load in 8051 code             |
| 10   | the same, again    | the same (none after its reference) |
| 11   | Ign_Offset to      | Advance, its flags (the cuts the    |
|      | Ign_Slew (fmt 8)   | 8051's; counts, flags its own)      |
| 12   | Main_Tick's start  | StartFlags; BoostCount its own      |
|      | mode (fmt 8)       |                                     |
| 13   | (format 9)         | none: the tick's values, sent       |
| 14   | Speed_Count and    | none sent: the board's Rpm,         |
|      | Idle_Spark (fmt 9) | IdlePrev, AdvanceDyn at idle        |
| 15   | the tick's work    | none sent: the board's switches,    |
|      | (format 10)        | load, enrichments, filters          |
| 16   | lambda (format 11) | none sent: the board's integrator,  |
|      |                    | loop and sensor's bits              |
| 17   | the idle control   | none sent: the board's target,      |
|      | (format 11)        | integrator, ramp, high phase        |
| 18   | Main_Map and       | none sent: the board's filters; the |
|      | Accel_Pulse (f 12) | pulse into the 8051's MAP take      |

### Inputs the snoop makes (format 4)

Format 4 (DME-Sim's `experiments/coproc_adc`) lets the board make a task's ADC bytes itself, from
the reads its snoop sees (`docs/snoop.md`), so the 8051 doesn't send them. The mark's ninth and tenth
bytes are the address of a table: a count, then for each byte its RAM address, its ADC channel, the
way and a map's id. The ways are rom_lean's: 0 the channel's last result (the battery, the fuel
quality), 1 its last two averaged as Ring_Average (the AFM, the MAP sensor), 2 its last complemented,
through the map (Ntc_Linearise: the temperatures). A description's input with 80h set is one of
those, its RAM address below: the unit names only the others to the 8051 (Co_Task sends one at least,
so a task keeps one sent), and copies it in before the task. The unit makes each byte as its
channel's result comes (map_unit_adc, from the snoop's interrupt), so a task's answer waits for no
map lookup. The board's bytes are its latest: the 8051's AFM and MAP bytes were the tick's, its
temperatures the slow work's.

### The paired core (formats 6 to 15)

Format 6 (DME-Sim's `experiments/rom_pair`, its docs/Paired_Core.md; `pair.cpp`) makes the board
keep the crank for an 8051 that keeps no tooth chain. Every tooth's interrupt fetches INT1's vector
(0013h), and the board writes that vector before each tooth: a RETI for a plain tooth, or an AJMP
to the event of the tooth to come (an ADC read, the KLR strobe, the coil's charge, the spark's arm).
It counts the teeth by the vector's fetches, takes the latch's tooth at each reference by the
teeth's times, times each firing at slot 0's tooth, and plans the coil after each spark with
rom_lean's arithmetic: Spark_Plan, Dwell_Plan, Spark_Load, Period_T64, bit for bit. It writes the
arm's TL0 load into the arm's handler a tooth before it.

The mark's 13th and 14th bytes are the address of its table (Co_Pair):
- the teeth a firing and the firings a turn;
- the crank events: each its tooth in its firing and its handler;
- the coil's handlers;
- the live bytes: the arm's two operands, and the opcodes of NotSynced's and ToothFault's at the
  8051's reference;
- page 0's marks: the ping (the heartbeat's operand after it), the count lost, the spark;
- the coil's numbers (SPARK_B, ARM_OFS_S, ARM_MIN_S, MARGIN, FLOOR_TEETH, RECIP32) and the
  latch's (TEETH_HIGH, and whether fall 1 is the latch's tooth or the one after);
- the RAM bytes it takes from the unit: the charge's time (task 3's outputs) and the advance
  (task 8's input).

Of the 8 KiB the board writes only the window's page and these live bytes, so that the 8051 never
fetches a torn instruction:
- A RETI is one byte.
- An AJMP goes operand first, then opcode.
- The handlers are in one page, so one event follows another by the operand alone.

Each ping moves the heartbeat on, and a ping that stands still for 45 ms stops the engine (the
8051's). `pair_test` runs the ported routines for DME-Sim's checks.

Format 7 (step 3.2) adds the pulse: tasks 9 and 10 work out rom_lean's pipeline stages 5 to 7
(Fuel_Maps or Fuel_Crank, Fuel_Time and Fuel_Mode) bit for bit, the turn's pulse and the pulse made
again before its reference. The task's TH0 load (its start and its overflows) goes into the 8051's
code: the table adds two places the 8051 takes a load from (at a pulse's end, and while TH0 is
stopped), each an AJMP whose operand is a switch, and its two copies of `MOV TH0,#start; MOV
InjHi,#overflows`. The board writes the copies not in use, then turns each switch (one byte), so the
8051 loads a whole pair, the old or the new. A pulse made again after a reference is not written.
The task takes up to about 11 us, so the 8051 reads its first output 34 us after its last input.

Format 8 (step 3.3) adds the advance's rest, start mode and the injection's phase:
- Task 11 works out rom_lean's pipeline stage 4 (Ign_Offset to Ign_Slew: the target, the overboost
  guard, the overrun cut and its resume, the slew), and task 12 the tick's start mode with its
  cold-start variants and the overboost guard's periods, bit for bit.
- The tasks keep their own state in the board's copy of the 8051's RAM, never sent or taken back:
  the counts (SlewCount, BoostCount, InjCount), the advance's target, and the flags only they read.
  Task 11 takes 3 bytes and gives 2. The 8051 tells the board where it moved those counts, by three
  more page-0 marks (each a RET): the engine stopped (the count lost too; InjCount 0, CrankDecay
  cleared), a firing (SlewCount one less) and an injection counted (InjCount one more, to 80h). The
  8051's start clears the copy.
- The board owns the 720-degree phase. At each reference it turns the next one's and writes the
  reference's AJMP's operand (0004h: to the injection's handler or the one that leaves it out) and
  the opcode of the 8051's copy. At slot 0's tooth of the turn's first firing it decides the turn
  (starting, its pulse; a turn the phase leaves out, none; over Cal_RevLimit or in a cut, a cut;
  else its pulse) and writes Main_Turn's SJMP's offset.
- The table adds the reference's two handlers, the SJMP and its three targets, the copy's opcode,
  what the cut reads (Cal_RevLimit, the speed byte, StartMode, FuelCut, BoostCut), then the marks
  and the places they change.

Format 9 (step 3.4, DME-Sim's docs/Paired_Pipeline.md) moves rom_lean's per-firing pipeline onto
the board, which runs it itself at slot 0's tooth:
- **Its level.** An interrupt of its own below the bus's (SPARE_IRQ_0 at the lowest priority), which
  the bus level pends: the bus level's interrupts break into it, so the teeth and the window wait
  for nothing more. Its jobs run one at a time, in the order they came (a queue of 8).
- **The firing.** The firing's length (past 16 bits the speed byte from it, Capture_Long's), the
  turn's start (the slew's count; starting, the injection counted; at the turn's first firing the
  turn decided as in format 8), then at the rate (each firing under Cal_PipeRpm, else the turn's
  first) the speed's count and the idle spark (task 14), the advance's sum and rest (tasks 4 and
  11), the plans' advance, and the turn's pulse (task 9), all bit for bit.
- **The other jobs.** Each ping: the speed byte's bound as the engine stops, and the heartbeat,
  which so moves only while this level runs. The tick's send (task 13: ten of the 8051's bytes, no
  outputs): the waiting pulse made again (task 10). Start mode's guard periods. The engine stopped
  (the stop's mark): the counts, then the stages with no firing and the pulse. A stop or the
  8051's start makes the jobs queued or under way stale: they give nothing.
- **The RAM's copy.** A job takes it at its start and gives back only the bits it changed at its
  end, each in one go with the interrupts held off, so that a window's task never tears them.
- **The take.** The results reach the 8051 as live operands, in two copies of a short routine (the
  count, the speed byte, the advance, the firing's length, the injection time, the dead time, the
  pulse's flags, the cuts' SETB or CLR, the phase's copy, AdvanceDyn and the pulses' counts): the
  board writes the copy the switch (an AJMP's operand) doesn't point to, turns the switch, then
  moves the count the 8051 compares at Pair_Count, so it takes a whole copy, the old or the new.
- The table adds the take's places (the count, the switch, both copies), Cal_PipeRpm's and
  Cal_RemakeRpm's numbers and the bytes the take carries. The firing's and the injection's marks and
  Main_Turn's SJMP are gone (0 in the table).

Format 10 (step 3.5, DME-Sim's docs/Paired_Tick.md) moves the tick's work onto the board too:
- **The tick's job.** At the end of start mode's task (12), once a ping has come since the 8051's
  start, the board queues task 15 for its pipeline's level. It runs rom_lean's tick work bit for
  bit and in its order: the throttle switches (Throttle_Switches_Table, by the throttle's byte,
  which the snoop makes from slot 4's read: a new Co_Snoop entry, channel 6), the after-start
  enrichment and the acceleration enrichment's decay (on the tick counter task 12 was sent, one on),
  the dynamic spark's speed filter, the AFM's rise (with the tip-in retard and the enrichment's
  test), the load filter's coefficient, the load (task 7), the load's byte and the warm-up's weight.
- **The take** grows: each copy also moves the load's byte, the acceleration and after-start
  enrichments (the 8051's stream sends them) and AdvanceDyn, now the board's at idle and off idle,
  and copies the two switches' bits. MOV R2's operand counts the tick's results: a new count starts
  the 8051's lambda. A copy is 57 bytes (format 9's 41).
- **Start mode's task** takes the snooped AFM too, and at start mode's end sets the AFM's filter to
  it in the board's copy; the first stop's run after the 8051's start sets it too (as
  Power_Up_Inputs did).
- **The tick's send** (task 13) carries lambda's integrator and the idle target alone.
- The table adds the RAM addresses the take copies (Load, AccelEnrich, AfterStart), the switches'
  bits, AfmFilt's and Afm's. Format 9's take is not read any more.

Format 11 (step 3.6, DME-Sim's docs/Paired_Lambda_Idle.md) moves the whole tick onto the board,
with lambda, the idle valve's control and the log; the 8051 does no serial:
- **The tick's job** at each ping (the 8051 pings after its Tick_Stop), in rom_lean's order: the
  speed byte's bound and the throttle switches (task 15's first part), Tick_Stop's open loop (task
  16), start mode and the guard's periods (task 12 on the job's copy; the window asks for it at the
  8051's power-up alone), the rest of task 15, the tick counter (the board's own), lambda's timer
  and lambda (task 16), the waiting pulse made again (task 10; since the levels, an L1 job after the
  tick's commit), every second tick the idle control's state and a duty (task 17; a duty too when a
  stop's run asked for one), and every Cal_StreamTicks ticks the log's frame (since the levels,
  after the pulse made again). Tasks 15 to 17 run in parts there (`unit_task_part`).
- **The pins.** The 8051 tells its oxygen sensor's comparators and its A/C request by calling one of
  eight RETs in page 0, two bytes apart; the board keeps the three bits in its copy (PinBits).
- **The take** carries what the 8051 uses: the count, the MAP pulse's dead time, the pulse's flags,
  the idle switch's and start mode's SETB or CLR, and in registers the valve's duties made, the
  pulses' counts and the valve's high phase. A copy is 25 bytes.
- **The starting injection.** At slot 0's tooth the board points Main_Firing's SJMP at the injection
  or past it by its start mode, and counts what it pointed at.
- **The reference's flags** go: NotSynced, ToothFault, the phase's copy and RefMissing (the
  reference's check, now the board's: a turn's first firing with no reference since the last) are
  in the board's copy alone, for the log.
- **The log.** Each frame (rom_lean's: A5h 5Ah, the count, the bytes Cal_StreamAddresses lists from
  the unit's copy, with those bits as the bus level has them, then the sum) goes into a ring of 256
  bytes. With `comms_mode` set to `log` (no session open), a comms session sends the PC the bytes
  put since it began as CommsData packets, paced as the comms window's (24 bytes or a millisecond);
  what the ring no longer holds is lost, so nothing waits on the PC.
- The table adds the marks' first address and the pins' byte, the log's bits, the SJMP and its two
  targets, TickCount's and LamInt's addresses, Cal_StreamTicks and Cal_StreamAddresses, and the
  high phase's bytes. The flags' opcodes and the phase's copy's are 0.

The levels (DME-Sim's docs/Paired_Levels.md; the image is format 11's, unchanged) put the tick out
of the firings' way:
- **L1, the engine's events** (`pair_control`, SPARE_IRQ_0 at 80h, nothing else there): a firing,
  the stop, start mode's guard period and the pulse made again, one job a run (the next pended
  again, a tail-chain).
- **L2, the tick** (`pair_tick`, SPARE_IRQ_1 at C0h): each ping queues its tick (4 deep), which runs
  on a copy of its own. Its commit holds L1 off by its enable bit (ICER, then ISER), and if an L1
  job committed while it ran, it runs again on that job's results; so every outcome is that of
  whole jobs in some order. At the commit: its changed bits, start mode's end for the phase (task
  12 leaves it to the commit), its counts, its take, the heartbeat (only if L1 has taken every job
  queued before the tick began) and the pulse made again, queued for L1, which runs it as L2 lets it
  go. Then the log's frame, from the unit's copy as it is then.
- **The interrupts that run from flash** (USB's, the comms window's on PIO0 and the SDK's alarm
  pool's) go from the SDK's 80h to C0h, beside L2: none can hold up L1.
- **Quicker bookkeeping:** a job's copies four words a step (LDM, STM), its changed bits found in
  registers, the speed byte's bound and the frame's count by the unit's reciprocals.
- **Counts for the PC** (parameters): `pair_events` gives L1's jobs, those lost to a full queue, the
  most waiting at once, the longest from a push to its end (us) and those over 65 us; `pair_tick`
  gives L2's ticks, those run again, late and lost, the longest from a ping to its end (us) and
  those over 1 ms. Format 24 adds `pair_knock`: L2's knock work's ticks, the knocks told, those
  learnt, the give-backs, the merges and the line's faulty flag; format 25 `pair_film`: L2's film
  work's ticks, the intakes and injections kept, the notes lost and the resets; format 26
  `pair_term`: the term's R and F, the gains for a rise and a fall, the ticks a term was made;
  format 27 `pair_fill`: the manifold's take (0.1 mg), the ticks a take was made, the two MAP
  reads and the take filtered (signed, 1/16 of 0.1 mg); format 28 `pair_chamber`: the chamber's
  warm-up (1/65536), the ticks it moved and the last tick's way (1 toward hot).

Format 12 (step 3.7, DME-Sim's docs/Paired_Map_Pulse.md) moves the MAP pulse onto the board:
- **The MAP job.** The snoop's interrupt tells the board each slot's read (format 5's table); at the
  two the table names as the MAP's (slots 3 and 9) it queues a MAP job for L1 with the read's byte,
  the interrupts held off for the push (the map unit's interrupt pushes too). The job runs task 18
  (rom_lean's Main_Map for that read and Accel_Pulse's arithmetic, bit for bit) on the unit's copy
  as it stands: the read's rise over its filter (the board's own, FFh at the 8051's start), none
  at idle or starting, less the deadband, x the gain by coolant / 32; then 64 cycles a unit, and
  with the dead time TH0's load for a pulse of its own. It takes no copy and gives none back, and
  the tick doesn't run again after it (it writes nothing the tick reads).
- **The MAP take.** A pulse due goes into the copy of Map_A or Map_B not in use (MOV
  MapTaken,#count; MOV R4, R5, R6, R7,#n: a pulse of its own's TH0 start and overflows, the pulse on
  lengthened by R7:R6), then Map_Take's AJMP is turned to it and Map_Count's operand moved on, as
  the take's. The 8051 applies it as Accel_Pulse did.
- **The take** loses the dead time, the idle switch and start mode (the MAP pulse's): 18 bytes a
  copy.
- The table adds Map_Count, Map_Take, Map_A and Map_B, the MAP reads' slots and the filters'
  places; `pair_map` gives the MAP jobs and the pulses given.

Format 13 (step 3.8, DME-Sim's docs/Paired_Slow_Work.md) moves the slow work onto the board, and the
8051 asks it for no task through the window:
- **The slow channels' turn.** Slot 5's `MOV P2,#channel` has a live operand: the board writes the
  channel slot 5 converts next, so every conversion there is a real one.
- **The slow job.** At slot 8's read (the table's slow slot), which collects slot 5's conversion,
  the snoop's interrupt queues a slow job for L1 with the channel it took from slot 5's read. The
  job writes the next channel in turn (Cal_AdcNext's byte for the channel) into slot 5's operand,
  then does the work on the result's channel on its copy, rom_lean's Main_Slow and its second tasks
  bit for bit: tasks 0 and 2 on the coolant, 1 on the air temperature or the fuel quality, 3 every
  time. A tick it broke into runs again (the tick reads the slow factors).
- **Power-up.** At the 8051's start the board sets slot 5's operand to the first channel and
  IsvRamp to FFh in its copy. The first stop's run after it runs twice at L1: start mode (task 12)
  and tasks 0, 3 and 1, then the stop's stages and task 2 (rom_lean's order).
- The table adds slot 5's operand's place, the slow result's slot, Cal_AdcNext's place, IsvRamp's
  and the air's, coolant's and fuel quality's bytes; `pair_slow` gives the slow results worked on.

Format 14 (DME-Sim's docs/Paired_Transients.md, the owner's choice of 2026-11-09) carries the MAP
pulse's small rises:
- **The carry.** Task 18 keeps, for each MAP read's slot, a rise at or under the deadband, in a
  byte of the unit's copy of the RAM that its description names (cleared with the rest at the
  8051's start), and adds it to that slot's next rise: the deadband is paid once on the sum. A
  read with no rise, the idle switch or start mode ends it.
- **The switch.** The image's Cal_MapCarry, whose address the description holds, turns it on (1)
  or off (0: each read pays the deadband, as format 12's).
- The table is format 13's.

Format 15 (DME-Sim's docs/Paired_Tip_Outs.md, the owner's of 2026-11-09) cuts the pulse after a fall
of the MAP:
- **The fall.** At each MAP read, a fall below the slot's filter past the image's Cal_DecelDeadband,
  each read alone (falls are not carried: steady reads sit a count or two under their filters), x
  Decel_MapGain by coolant (a map of the unit's, id 58) / 32. The units are owed to the pulse (a
  byte of the RAM's copy, at most 255); a fall gives no MAP pulse and ends a rise's carry.
- **The cut.** The pulse task takes the units owed off the turn's pulse, 64 cycles each, down to
  Cal_InjMinTime, and keeps the units it took for the pulse made again, which takes as many. None
  while starting.
- Task 2 looks the gain up at each coolant result, as it does MapGainNow, into a byte of its own
  (DecelGainNow): the MAP job runs on the RAM's copy as it stands, whose coolant byte the snoop's
  bytes don't reach. Task 2's description adds the map's id and that output; task 18's that byte,
  the byte owed and Cal_DecelDeadband's address; the pulse task's its two bytes. The table is
  format 13's.

Format 16 (DME-Sim's docs/Paired_Knock.md, the owner's of 2026-11-10) logs the KLR's knock line:
- **The line.** The KLR's knock output (its pin 15, 12 V on a knock) on the DME's connector 10 reads
  low at P3.4. The 8051 reads it at slot 10, before its strobe resets the KLR and ends the pulse;
  high, it fetches a mark in page 0 (an AJMP back), which the snoop sees.
- **The count.** The KLR judged the firing before that slot 10's. The unit counts the knock at that
  firing's place in the 720 degrees it counts itself (2 x firings places, A on: the turn's half,
  then its firing; the half the other at each turn's end), a byte of its copy of the RAM each,
  wrapping at 256 and cleared at the 8051's start; none while not in step. With no cam sensor the
  places are the unit's own: after the count is lost one may come back a turn on (A as C).
- Log only: nothing acts on the counts; the image's stream list carries them.
- The table adds the mark (A0-A7; 0, none, for a car without a KLR) and the first count's address.

Format 17 (DME-Sim's docs/Paired_Maps.md, the owner's of 2026-11-11) puts the maps on free axes:
- **An axis** is its input's RAM address, its count of points, then the points, rising (none below
  the one before). A one-axis map's values follow its axis; a two-axis map's second axis follows
  the first, then the values a row at a time. The index, the ids and the tasks are as before.
- **The lookup** is the factory ML3.1's arithmetic (Map_Axis, Map_Row, Interpolate): the highest
  point at or below the input, searched from the top (the first below them all, the last above
  it), then from + (to - from) x distance / width, its size rounded half up, divided by the
  reciprocals (the quotient at most one too high); on two axes each row by the column, then
  between the rows. DME-Sim's `PointMaps.Lookup` is its twin. Formats 2 to 16 keep the factor
  form's lookup, in a function of its own.
- In DME-Sim, rom_pair's maps at every input: 138 cycles a lookup on one axis on average, 331 at
  most; 295 on two (the 951's; the 944's 246), 610 at most, a step of the search about 10 cycles.

Format 18 (DME-Sim's docs/Paired_Precision.md, step A, the owner's of 2026-11-11) puts the speed in
16 bits:
- **The P28's own values** (`map_unit_owns`): 80h the speed in rpm, 81h the air of a firing
  (format 20), 82h the idle target in rpm. An axis whose input is 80h or on reads one, its points
  words, high byte first, rising; a map's index entry with 40h beside its axes has 16-bit values.
  The lookup is format 17's arithmetic; on an own axis its search is by halves (the points rise),
  and a division past the reciprocals goes by subtraction (a quotient under 8) or to the SIO's
  divider (`map_unit_divide32`: its state saved and put back when dirty, as the SDK's interrupt
  code does). The 8-bit maps keep format 17's lookup.
- **The speed in rpm**: 40 x SPEED_K over each firing's length, rounded, at most FFFFh, in the
  firing's L1 job; at the tick at most 40 rpm a tooth a tick; at the engine's stop the byte's x 40.
  The tick works on a copy of the own values taken with its copy of the RAM, given back at its
  commit.
- **The tasks**: the load from the firing's length (50 x the flow x P / SPEED_K, task 7's data
  adding FirePeriodL's and FirePeriodH's addresses and SPEED_K); the speed thresholds in rpm (their
  constants words, the speed-valued maps 16 bits, the pipeline's rates words at the pair table's
  end, u + 137, Idle_Ramp's speed a word at task 17's end); the idle target in rpm and its error
  (`fine_error_rpm`, pair_test 25), the byte IdleTarget its nearest.
- **The log**: list addresses 80h to 85h are the own values' bytes, high byte first.
- In DME-Sim, rom_pair's maps of build 6: 178 cycles a lookup on one axis on average, 337 at most;
  415 on two (the 951's; the 944's 387), 757 at most. L1's longest job in the car to 7,000 rpm 28.7
  us (format 17's 27.7).

Format 19 (DME-Sim's docs/Paired_Precision.md, step B, the owner's of 2026-11-11) puts the spark in
1/64 tooth:
- **Signed words:** 20h beside 40h in a map's index entry makes its words signed (two's complement).
  The lookup interpolates them in offset binary (8000h flipped), whose unsigned order is the signed
  one, and flips the value back; 20h means nothing beside bytes or before format 19. A map on one
  axis has a path of its own for words, on the P28's own input (`own_one`) or an 8051 byte
  (`byte_one`).
- **The own values** 83h to 87h, signed, in 1/64 tooth: the advance's slow sum (task 2), its sum
  (task 4), the advance (task 11: its target the sum with the offset by speed, held within
  Cal_AdvanceMax and the word after it, Cal_AdvanceMin; no halving), its adjustment (the idle spark,
  exact; the dynamic spark; the tip-in retard) and the plans' advance (their sum at the stages'
  end). The bytes Advance and AdvanceDyn are their nearest half-teeth (the idle valve reads
  AdvanceDyn). The constants in quarter- or half-teeth are signed words; a slew's firings a byte,
  its step a word after it. A task is given the own values of its copy of the RAM.
- **The plan:** `spark_place` at the advance in 1/64 tooth (pair_test 26): the place SPARK_B a tooth
  on less 4 x the advance; a byte's advance x 32 is rom_lean's Spark_Place_A.
- **The log:** list addresses 80h to 8Fh are the own values' bytes, high byte first.
- **Its time:** a task's description is read through pointers (`task_of` keeps it within the 64
  KiB, so a byte of it needs no mask) and the own values are copied four words a step. L1's longest
  job in the car to 7,000 rpm 29.1 us (format 18's 28.7); in DME-Sim, rom_pair's maps of build 7,
  their words looked up as words (build 6's figures above read them as bytes): 197 cycles a lookup
  on one axis on average, 375 at most; 425 on two (the 951's; the 944's 397), 801 at most.

Format 20 (DME-Sim's docs/Paired_Precision.md, step C, the owner's of 2026-11-12) puts the load in g
a cylinder:
- **The air of a firing** (81h, 0.1 mg): the flow x the firing's length / 3,000, rounded, at most
  FFFFh, filtered by LoadK as the load is, in the load task beside LoadHi:LoadMid (`filter_air`,
  pair_test 29); the filter's fraction is in bits 16 to 23 of its own word, which a lookup reads to
  16 bits. Starting, Cal_StartAir (a word; its place in the tick's work's data after WarmWeight's).
- **The tasks:** the slew's, the dynamic spark's and lambda's load thresholds and the overboost
  guard off the MAP (the 944's) read the air against words; the acceleration's dynamic spark the
  air before the tick's load task, as the byte it read. The load byte is made as before.
- **The log:** list addresses 82h and 83h are the air's bytes (the own values' as at format 18).
- **Its time:** L1's longest job in the car to 7,000 rpm 29.2 us (format 19's 29.1); in DME-Sim,
  rom_pair's maps of build 8: 204 cycles a lookup on one axis on average, 382 at most; 518 on two
  (the 951's; the 944's 513), 856 at most.

Format 21 (DME-Sim's docs/Paired_Precision.md, step D, the owner's of 2026-11-12) puts the fuel in
16 bits on the air's base:
- **The fuel's maps** are words, 8000h a whole fuel (40h beside their axes), and so are Cal_FuelTrim
  and the fuel's constants. The product is in 16-bit mantissas with exponents (`F16`: m x 2^(e -
  15), a product of two in 32 bits, its top 16 bits kept).
- **The base:** the slow work makes K, the cycles a turn takes for 0.1 mg of air at lambda 1, from
  Cal_Stoich and the four words after it (the injectors' flow at its rated pressure, the fuel's
  density, the rail's pressure: `fuel_k`, the SIO's divider and a root a bit at a time), and the
  slow factor K x the trim x Fuel_AirTemp into FuelFactorH:L and FuelShift (signed). The time a turn
  is the air of a firing x it x the enrichments x Fuel_Main or Fuel_Idle (`fuel_running`); starting,
  Cal_StartAir x it x Cal_StartFactor x the cranking's (`fuel_starting`); then Fuel_Mode as before.
- **The enrichments** are the P28's own words (88h to 8Bh: the warm-up, its weight, the after-start,
  the acceleration's; MAP_UNIT_OWNS 16, the levels copying 12), their bytes beside them their
  nearest counts; the after-start and the acceleration's fade in shares of a count each tick
  (`fade`, `fade_share`), at today's rates. The 8051's start clears them.
- **The log:** list addresses 90h to 97h are their bytes (94h and 95h the after-start, 96h and 97h
  the acceleration's).
- **The checks:** pair_test 30 (K), 31 and 32 (the time a turn running and starting) and 33 (a
  fade's share), against DME-Sim's twins.
- **Its time:** L1's longest job in the car to 7,000 rpm 29.8 us (format 20's 29.2), after the own
  values' give-back went into a function of its own (`give_owns`) and the running product inline;
  the bank 59.5 KB.

Format 22 (DME-Sim's docs/Paired_Precision.md, step E, the owner's of 2026-11-12) puts the MAP pulse,
its cut and the dead time in machine cycles:
- **The MAP pulse** (task 18) is the rise past the deadband x MapGainNow / 32 cycles (MapGainNow 1/32
  cycle a count of the MAP), from 32 cycles on and at most 16,320; a pulse of its own the dead time
  and that, a pulse on lengthened by it (`map_lengthen`: less the 4 cycles Map_On's stop of TH0 adds,
  the low byte none or 32 at least, so that TH0 less it can't overflow again while an overflow waits
  for its held-off handler). A fall past its deadband owes x DecelGainNow / 32 cycles (`owe`), which
  the pulse task takes off the turn's pulse down to Cal_InjMinTime exactly.
- **The gains:** Accel_MapGain's and Decel_MapGain's words are ug of fuel a cylinder a kPa; task 1
  makes their factor from K (`map_gain_k`: K x Cal_Stoich x Cal_MapPa / 156,250) into MapK, task 2
  the two words by coolant from it.
- **The dead time:** Inj_DeadTime's words in cycles, looked up by task 3 at each slow result into
  DeadNow, so that the firing's job reads it; the pulse task reads DeadNow. The turn's pulse so has
  the battery's read (each firing's slot 2) the pulse task looked it up with; a pulse made again at a
  tick between that read and the slow result (slot 8) has the read before, where format 21's looked
  it up itself: a count's dead time behind while the battery moves, after the start (left so, the
  owner's of 2026-11-12).
- **The words** are in the RAM's copy, low byte first (the address its description names and the
  next): MapGainNow, DecelGainNow, DeadNow, DecelOwed, DecelCut; MapK three bytes (the mantissa low
  byte first, the exponent).
- **The checks:** pair_test 34 (the gains' factor from K's constants and Cal_MapPa), against DME-Sim's
  twin.
- **Its time:** L1's longest job in the car to 7,000 rpm 29.4 us (format 21's 29.8: the dead time's
  lookup out of the firing's job), the slow job 14.9 us; the division and the root are functions now
  (the slow work alone calls them); the bank 60.5 KB.

Format 23 (the owner, 2026-11-12) goes with the 8051's Map_On testing TF1 in its stop of TH0: an
overflow waiting there (TH0's handler held off by Map_Apply) is the handler's first, then the take
again, so a lengthening by any low byte loses no overflow. `map_lengthen` gives the pulse less the
stop's 5 cycles, exactly (format 22's low byte of none or 32 at least goes).

Format 24 (DME-Sim's docs/Paired_Knock_Retard.md, the owner's of 2026-11-15) learns a knock
retard at each firing place:
- **The places** are lettered by crank angle: A, C, D, B in firing order (A and D share one, as B
  and C do); format 16's counts are kept by these letters.
- **The maps** (bank 2, `.store` in STORE_RAM at 0x21020000: nothing loaded, zeroed by pair_start;
  later the store's): a word naming the layout, then four maps of 8 x 8 points on the P28's own
  speed and air (the table's axes), each point 32 bits in 1/65536 of 1/64 tooth.
- **L2, once a tick** after the tick's job and before its frame: the knocks since the last tick;
  after a return to step (a sync) each pair's maps their lower; a knock under Cal_KnockRpmMin or
  after the idle switch has been closed Cal_KnockIdleTicks ticks marks the line faulty till the
  board starts again (a flag bit in the unit's copy, the log's); where it learns (in step, not
  faulty, the idle switch open, at or above both axes' first points) a knock adds Cal_KnockStep to
  the four points around the operating point by their interpolation weights (to Cal_KnockMost), a
  tick without one gives Cal_KnockBack back by the same weights (to 0); the four retards applied
  (none at the idle switch) are own values 8Ch-8Fh, which L1 doesn't copy (MAP_UNIT_USED stays 12).
- **L0's plan** takes the planned firing's retard off the plans' advance, held at 0 at least: one
  load.
- **The table** adds the map's axes (0: none, the 944's), its constants' address and the faulty bit
  at u+141 to u+145; the image's stream list may name 98h-9Fh (the retards). The log's ring is
  1 KiB.
- **Its counts:** `pair_knock`. **Its time** (DME-Sim's core): L2 58.1 us at most with it, a tick's
  knock work with a merge 11.0 us; L0's runs 6.1 us at most running. The bank 62.4 KB.

Format 25 (DME-Sim's docs/Paired_Wall_Film.md, step 1, the owner's of 2026-11-15) keeps a port film
at each firing place, logged; no pulse changes:
- **The notes,** in a ring of 32 (`film_note`): L0's at the reference that injects (the waiting
  pulse's fuel, the pulse less the dead time, which the pulse task now gives pair_pulse), at the
  table's intake tooth in each firing (the next place's intake ended, by its letter) and at slot 0
  for each starting injection; L1's MAP job's for each MAP pulse (none with the injectors held
  open), the interrupts held off. The 8051's start and the engine's stop reset the films
  (`film_reset`); a full ring loses its notes, counted, and the films start from 0.
- **L2, once a tick** after the knock work (`film_tick`): the four maps by coolant and the air of a
  firing, looked up on the tick's copy (the unit's own holds no coolant on the paired core: the
  snoop's byte goes over each job's copy), beta the strip + the evaporation x the cycle's time;
  each note in order, an intake's film = film - beta x film + X x the fuel since its last, X the
  open place's (the first intake after the turn's injection) or the rest's; after a return to step
  each pair's mean. The films (injector cycles x 256, 32 bits) are own values 90h-93h in cycles:
  MAP_UNIT_OWNS 32, the log's list may name A0h-A7h.
- **The table** adds the four maps' ids and the intake's tooth at u+146 to u+150.
- **Its checks:** pair_test 36 (the tick's film work), 37 (a note) and 38 (a reset), against
  DME-Sim's twin. **Its time** (DME-Sim's core): L2 56.1 us at most, 9.1 us more than without it;
  a tick's film work 17 us with 12 notes; L1 and L0 as before. The bank 64.8 KB: 724 bytes free.

Format 26 (DME-Sim's docs/Paired_Wall_Film.md, step 2, the owner's of 2026-11-17) inverts the turn's
pulse on the films:
- **L2, after the films** (`film_pulse_tick`, in bank 2: unit_ram.h's BANK2_CODE, `.store_code`):
  the term for the next pulse the pulse task makes or makes again, the waiting pulse's injection's
  while it may be made again (under the speed a pulse is made again under), else the one after it,
  the waiting pulse's fuel counted. Each place's film and its fuel as they will stand at its first
  intake after that injection (a place whose intake hasn't ended since the turn's injection has it
  first: `inducted`, a bit a place, cleared at the turn's note); R the places' mean of beta x film +
  (1 - X) x fuel, F = 4 / the sum of their (1 - X), one word for the pulse task (R the low half in
  cycles, F the high half in 1/8192; 0 while starting or before the open place is known), own values
  94h and 95h for the log. Then the MAP pulse's and the cut's gains, 1/32 cycle a MAP count: Film_Air
  (0.01 mg a kPa) x Cal_MapPa x the last running pulse's need over its air of a firing x F x
  Film_TrimRise or Film_TrimFall (1/32768) by speed, into MapGainNow and DecelGainNow with the
  interrupts held off; task 2 makes neither from format 26.
- **L1's pulse task** (`fuel_mode`): running, the time twice a turn is the need, the pulse (the need -
  R) x F before the shortest time, unless the need's pulse is held open (the injectors at their
  limit: the films change nothing there); the need and its air left for L2 (`pair_film_need`). A held
  pulse's fuel for the films is the injector open to the next pulse: 720 degrees running, a firing
  starting (it was the held pulse's length).
- **The table** adds Film_Air's, Film_TrimRise's and Film_TrimFall's ids, Cal_MapPa's address and
  MapGainNow's and DecelGainNow's at u+151 to u+157; `film_start` is in bank 2 now.
- **Its checks:** pair_test 39 (the term and the gains at once), `pair_term` for the PC. **Its time**
  (DME-Sim's core): L2 62.3 us at most, 15.1 us more than with no film work; L1 27.7 us, the
  unit's interrupt 6.0 us. Bank 3 63.5 KB (552 bytes free), bank 2's `.store_code` 5.0 KB.

Format 27 (DME-Sim's docs/Paired_Wall_Film.md, step 4, the owner's of 2026-11-17) takes the
manifold's filling off the need's air: on a rise of the MAP the AFM reads the air that fills the
manifold too, which the cylinders don't take.
- **L1's MAP job** keeps each slot's last read (`fill.reads`).
- **L2, after the films** (`fill_tick`, in bank 2 with its state: unit_ram.h's BANK2_DATA, in
  `.store_code`): the change of the two reads' sum since the last tick (each slot at its own crank
  angle every firing, so a change of the sum is the manifold's, not its pulsation's) waits
  Cal_FillDelay ticks and is lagged by Cal_FillLag (a share a tick), as the AFM's air follows the
  filling through its vane and the volumes before the throttle; then a firing's take, 0.1 mg: x
  Cal_MapPa x Cal_FillMass (the manifold's air a kPa) / 2 x a firing's length (30,000,000 us / the
  speed) over the tick's (from the pings' times), filtered by Load_Filter's coefficient as the air of
  a firing is, kept at 0 or more (a fall takes nothing). None while starting or at the first tick
  after the board's start, the 8051's or the engine's stop (the films' resets). Own value 96h.
- **L1's pulse task** (`need_air`): running, the need on the air of a firing less the take, at most
  half of it, none with the idle switch closed (the take there the reads' noise, as the MAP pulse
  gives none); that air left with the need for the gains (`pair_film_need`).
- **The table** adds Load_Filter's id and Cal_FillMass's address at u+158 to u+160 (Cal_FillDelay
  and Cal_FillLag follow Cal_FillMass in the image).
- **Its checks:** pair_test 40 (the take at once), `pair_fill` for the PC. **Its time** (DME-Sim's
  core, the levels' run): L2 76.2 us at most, 2.0 us more than with no take; L1 28.3 us (0.4 more), the
  unit's interrupt 6.0 us. Bank 3 63.7 KB (352 bytes free: the take's state and code are bank 2's),
  bank 2's `.store_code` 5.5 KB.

Format 28 (DME-Sim's docs/Paired_Wall_Film.md, step 5, the owner's decision 4 of 2026-11-15) blends the
films' maps by the chamber's warm-up: how the films take and give fuel depends on how far the chamber's
surfaces (the valve's back, the cylinders' walls) have come toward their running temperatures over the
coolant, which DME-Sim's engine warms first order over each cycle that fires and cools over each that
doesn't (its heat.warmUpTime, 20 s, assumed).
- **The estimate** (`chamber`, in bank 2 with its code): soaked (0) as the board starts; once a tick, in
  L2's film work before the films' lookups (`chamber_move`), Cal_ChamberShare (1/2^20 of the way a tick:
  596, 20 s at the tick's 88.0 Hz) toward hot (1) while the engine is in step past start mode and its
  injections aren't cut (the turn's own cuts: over Cal_RevLimit, FuelCut, BoostCut), toward soaked
  otherwise. The step is made on the distance rounded down, so it never passes either end (an
  arithmetic shift of a small negative distance overshot soaked at the largest shares). Own value 97h
  (1/65536). From the sync, cranking counted, it led DME-Sim's chamber by 0.07 after a start; from start
  mode's end within 0.013 through a start, a hold and an overrun's cut.
- **The blend** (`film_values`, `map_unit_blend`): each of the films' four maps (format 25's, now the
  soaked chamber's) and the hot chamber's, on the same axes (`map_unit_same_axes`, checked as the board
  starts), cell by cell, the soaked word toward the hot by the estimate (1/16384), looked up once as
  `wide_lookup` looks a map up: the axes searched once, the blended corners interpolated. Two lookups
  and a blend of their values cost 12 us more on the film work; this 1 to 2 us.
- **The table** adds the hot chamber's four maps' ids and Cal_ChamberShare's address at u+161 to u+166.
- **Its checks:** pair_test 41 (the estimate moved at once), `pair_chamber` for the PC. **Its time**
  (DME-Sim's core): the film work at most 17 to 18 us, 16 with one set of maps; the levels' run L2 68.4
  us at most (its run-again ticks set it: format 27's run 87.5), L1 28.3 us, the unit's interrupt 5.8 us.
  Bank 3 63.6 KB (376 bytes free: the film's four lookups moved to bank 2), bank 2's `.store_code` 8.5 KB.

Format 29 (DME-Sim's docs/Paired_Wall_Film.md, step 6, the owner's of 2026-11-18) blends the cut's trim and
the warm-up enrichment by the chamber's warm-up too: with the chamber hot, the cut swept with it cool took the
warm tip-outs lean, and the warm-up enrichment, which DME-Sim's hot chamber's walls barely need, ran the cold
tip-ins rich.
- **The cut's trim** (`film_pulse_tick`): Film_TrimFall blended cell by cell toward Film_TrimFall_Hot (on its
  axes) by the last tick's weight (`chamber.weight`), looked up once (`map_unit_blend`).
- **The warm-up** (`pair_chamber_warm_up`, from the tick's `load_weight`): the warm-up (88h) blended toward
  the share of it a hot chamber keeps (Fuel_WarmUpKept by coolant, 1/65536) by the weight, before its weight
  by speed and load: warm + (warm x kept - warm) x the weight.
- **The table** adds Film_TrimFall_Hot's and Fuel_WarmUpKept's ids at u+167 and u+168.
- **Its checks:** pair_test 42 (the warm-up blended at once); the gains' blend through pair_test 39. **Its
  time** (DME-Sim's core, the levels' run): L2 68.7 us at most (68.4 with format 28), L1 28.3 us. Bank 3
  63.7 KB (344 bytes free), bank 2's `.store_code` 8.7 KB.

Format 30 (DME-Sim's docs/Paired_Fuel_Learning.md, step 2, the owner's of 2026-11-15 and 2026-11-18) learns fuel
trims from lambda and keeps them in the store:
- **The trims** (bank 2, `.store`: zeroed as the board starts, then the store's record): a word naming the layout,
  then an 8 x 8 factor map on the P28's own speed and air of a firing (the table's axes, Fuel_Main's points over
  the closed-loop region) and an idle factor, each a signed word in 2^-31 of the factor (0: x 1.0).
- **L2, once a tick** after the film work and before the frame (`trim_tick`, in bank 2 with its state, the axes'
  points taken into RAM at the start): where it learns (in step, past start mode, lambda's loop closed
  Cal_TrimClosedTicks; fully warm: the coolant's own warm-up (88h, before the chamber's blend) none, and no
  after-start (8Ah) or acceleration (8Bh) enrichment; no MAP pulse given and no pulse cut owed or taken for
  Cal_TrimQuietTicks; the speed and the air within Cal_TrimRpmBand and Cal_TrimAirBand of the steady spell's start
  for Cal_TrimSteadyTicks; Cal_TrimLearn on, read each tick), the four points around the operating point move by
  their interpolation weights' shares of LamInt's offset from 128 x Cal_TrimStep (1/2640 of the offset: 30 s on a
  point), the idle factor by the whole of it with the idle switch closed, each within Cal_TrimMost (12.5%). The
  factor in use (own value 98h, 8000h x 1.0): 8000h while start mode is on, and at the 8051's start (the bus level:
  its first slow work comes before L2's tick); the idle factor with the idle switch closed; else the map's (each
  point rounded to 2^-15, its four points' weighted sum), and past the closed loop's limits (Cal_LamRpmMax,
  Cal_LamLoadMax, Cal_LamMapMax) none leaner than 8000h. The flag TrimLearning (24h.1) in the unit's copy, the log's.
- **Task 1** (`fuel`, `trimmed` in bank 2): the slow factor x the factor in use (one load of own value 98h, which no
  level copies, and f16_mul's product); 8000h or none (0: before format 30) leaves it as it was, bit for bit.
- **The store's second kind** (store.cpp, STORE_TRIMS): 130 bytes, each point's factor less 1 in 2^-15 (rounded, a
  signed word high byte first), the map's 64 then the idle factor, in two parts; its key the CRC-32 of the trims'
  layout word, their axes, Fuel_Main's, Fuel_Idle's, Fuel_AirTemp's and Inj_DeadTime's bytes (from the index),
  Cal_FuelTrim's 16 bytes and K's 10 (Cal_Stoich on). L2 looks at a part of each kind once a second, as at step 1,
  the kinds in turn so that no tick looks twice, and its store work waits for the next tick when the tick's job ran
  again (those are L2's longest ticks).
  `store_clear=trims` clears the trims at L2's next tick (the engine running or not), `all` both kinds.
- **The live copy** (`pair_live`): each kind as stored, at the table's place in the image's P28 half (the trims'
  130 bytes, then the knock maps' 128 if the knock work is on), written by thread mode after each record it has
  programmed and by the board's start from what it loaded (0, neutral, if nothing): the PC reads it as any image
  bytes, and a commit of the image carries what was there.
- **The table** adds the trims' axes' and constants' addresses (Cal_TrimLearn, then Cal_TrimStep, Cal_TrimMost,
  Cal_TrimRpmBand, Cal_TrimAirBand, Cal_TrimSteadyTicks, Cal_TrimClosedTicks, Cal_TrimQuietTicks), the bits
  ClosedLoop and TrimLearning, In5's, DecelOwed's and DecelCut's RAM addresses, Cal_LamRpmMax's, Cal_LamLoadMax's
  and Cal_LamMapMax's addresses, the key's four maps' ids, Cal_FuelTrim's and Cal_Stoich's addresses and the live
  copy's at u+169 to u+193. The log's list may name B0h and B1h (own value 98h).
- **Its checks:** pair_test 43 (the trims' tick at once), `pair_trims` for the PC (ticks worked, ticks learnt, the
  factor in use, the idle factor's 2^-15 off 1.0). **Its time** (DME-Sim's core): a tick's trims work 2.3 us at
  idle, 3.8 to 4.4 us off it; the levels' run L2 71.9 us at most (69.5 with the trims off), L1 28.3 us; four minutes
  of learning at idle and part load, records written: L2 93.6 us at most (89.7 off). Bank 3 63.8 KB (232 bytes
  free), bank 2's `.store_code` 13.7 KB.

Format 31 (DME-Sim's docs/Paired_Faults.md, step 2, the owner's of 2026-11-16 and 2026-11-17) records fault codes;
nothing acts on them:
- **The checks** (faults.cpp, bank 2), at L2 once a tick after the trims' work and before the frame, on the tick's
  copy: 19, each with a Porsche four-digit code from the image's table (0: none on this car), qualified by its
  confirm and heal times (ticks; a heal of FFFFh, the next drive without it). A code is pending while it is seen
  (tick after tick; counted up and down since the actions' first step, below), present (its record made) at its
  confirm time, gone once each of its causes has been tested clean for its heal time; checks that keep their own
  time (1124, 1132 at rest and at idle, the crank's leaky counts, the events) confirm when it is up. The sensors' look at the snoop's codes (`snoop_codes`: each channel's
  last result and the results so far) only while they are fresh: an input read in the last Cal_FaultRestTicks, or at
  rest when the last read was at rest (the 8051's at power-up). The control's look at lambda's and the idle
  control's bytes and bits and the trims' factor and steady count; the crank's and the P28's at the counts the
  levels keep (L0 two more: a turn's reference missing, the heartbeat's stop at the 8051's Pair_Lost). The limits
  (from Cal_FaultSettleTicks on) are taken into RAM at the start. The codes present now: own values 99h (codes 0 to
  15) and 9Ah.
- **The memory** (`fault_memory`, bank 2's `.store`): 232 bytes, a head (the drives, the clears, the faults lost to a
  full memory) and seven records of 32 (the code's place, its causes, present and this drive, its count, drives
  since last seen, first and last seen, an 18-byte frame of Cal_FaultFrame's list at its first confirmation, from
  the tick's copy and the own values). A new code takes an empty slot, else the oldest gone one; with every slot
  present it is counted as lost.
- **The store's third kind** (STORE_FAULTS): the memory as it stands, one part. A confirmation's record soon (at
  once, 10 s after the kind's last record of the power-up), a heal and a drive's count by the minute's rule; its key
  the CRC-32 of the layout's word, the codes (not their times) and the frame's list. Loaded at the start, each
  record's code in its state again and none of them this drive's.
- **The live copy:** the memory as loaded or stored, at the table's place in the image's P28 half (232 bytes).
- **The table** adds the code table's, the limits', the frame list's and the live copy's addresses, Cal_LamIntMax's,
  Cal_IsvCorrMax's and Cal_IsvCorrMin's, IdleIntHi's RAM address and O2MidBand's bit at u+194 to u+209.
- **Its checks:** pair_test 44 (the checks at once), `pair_faults` for the PC (ticks worked, the faults present and
  pending, confirmations, lost). They wait for the next tick when the tick's job ran again, as the store's look does
  (the owner's choice of 2026-11-19: those are L2's longest ticks). **Its time** (DME-Sim's core): about 5.6 us a
  tick; L2's longest 96.7 us on the 951 and 94.3 on the 944 (102.8 and 100.1 with the checks on every tick), L1
  28.5 us. Bank 3 65,440 bytes (96 free), bank 2's `.store_code` 23.2 KB.

Format 32 (DME-Sim's docs/Paired_Faults.md, section 3, the faults' actions' first step: the owner's fifth round of
2026-11-20 and 21) debounces the codes:
- **The count:** a code confirmed by its confirm time counts its ticks up and down in its timer (no byte more), for
  every format's codes: one up a tick seen, one down a tick that tests each of its causes clean, held by a tick that
  leaves one untested; pending above 0, absent again at 0, present at its confirm time's count. So a fault seen in
  more than half the ticks that test it confirms, and a glitch leaves nothing; counted in a row (format 31's first
  rule), a fault that came and went faster than its confirm time was never recorded. The checks that keep their own
  time, the heal, and a pending code from nothing at the 8051's start, as before.
- **1113's settle** (the owner's of 2026-11-21): the full-load signal closed is judged only once it has stood
  Cal_FaultFullTicks (9 ticks, 0.1 s), the engine running; till then 1113 is untested and its count held. At a snap
  open from a shut throttle the signal closes a tick or two before the air of a firing passes Cal_FaultFullAir, and
  nothing on such a drive tests 1113 clean, so the count would climb snap after snap (DME-Sim: about 1.8 a snap on
  the 951, a false 1113 after some 100 snaps).
- **The table:** the limits a word longer, Cal_FaultFullTicks after Cal_FaultDriveTicks, read from a format 32 image
  only (0 on format 31's: judged at once, as before); the map unit takes format 32. The memory's layout and key as
  format 31's, so a stored memory is kept.
- **Its time** (DME-Sim's core): bank 2's `.store_code` 72 bytes more (23,240: the count 4, the settle 68), bank 3 as
  before; L2's longest as before (96.7 us on the 951, 94.3 on the 944).

L2's room, on format 32 (DME-Sim's docs/Paired_Levels.md; the owner's choice of 2026-11-21, quicker code, no result
changed): at a part load after a start at 20 C, L2's longest was a tick whose job ran again with the log's frame due,
103.1 us on the 951 and 104.5 on the 944, past its 100 us.
- **The films' four blends at once** (`map_unit_blend_four`): when the board's start finds the four soaked maps on
  one pair of axes with their hot twins (`chamber.shared`, as format 32's tables have them), `film_values` finds the
  inputs, their places and the cells' offset once, then blends and interpolates each pair as `map_unit_blend` does.
  The inputs are the tick's copy and the air of a firing, which only L2 writes, so one read is each blend's read.
  Else the four blends as before.
- **The frame's loop:** the image, the list, the copy, the own values and the log's count held in registers through
  the frame, the count stored after each byte as before; `make_frame` in bank 2 with L2's other work.
- **Its time** (DME-Sim's core): the films about 1,100 cycles less a tick, a frame due 1,000 to 1,300 less. L2's
  longest at that part load 94.2 us on the 951 and 96.4 on the 944, warm 88.6 and 86.9 (96.7 and 94.3). Bank 3
  65,136 bytes (400 free: `make_frame` moved), bank 2's `.store_code` 25,804. Each part's arithmetic as before (the
  film work against DME-Sim's twin at random points; a start at 20 C and its part load on the 944, sparks,
  injections, cycles and all 145,854 log bytes as on format 32's bank). What moved is when L2 writes and reads what
  another level reads or writes: the films' term and gains and the trims' factor some 4 us earlier, the manifold's
  take reading the MAP's reads earlier, a frame's copy taken earlier. So beside format 32's bank a drive is the same
  until such a read falls in between (DME-Sim: the 951 at a part load after 102 s, the 944 warm after 41 s, an
  injection 0.1% and 0.5% apart; warm on the 951 one frame's byte, the car the same).

Format 33 (DME-Sim's docs/Paired_Faults.md, section 3, the faults' actions' second step) acts on lambda and the
trims. No byte of the image's table more: the format alone says so, and the map unit takes format 33.
- **The trims** (`trim_tick`) learn by the faults present now (own value 99h, written by the last tick's checks):
  nothing while 1112, 1113, 1114, 1121 or 1125 stands, and only toward rich (LamInt over 128) while 1123 or 1124
  does (faults.h's `FAULTS_NO_LEARNING`, `FAULTS_RICH_LEARNING`). The factor in use as it stands, the knock maps as
  before (1131 alone stops them).
- **Lambda's loop** is held open for the drive once its integrator has stood at 0, the sensor reading rich, for
  1123's confirm time: faults.cpp counts the drive's ticks at that fuel-off limit up and down by 1123's rule (one up a
  tick closed at 0, one down a tick closed above it; `fuel_off`, Faults' word at 32) and sets `fault_loop_open`, which
  task 16 (`lambda_run`, bank 3) takes as one more reason to open the loop in the next tick's job (LamInt x 1.0,
  ClosedLoop cleared). Each drive's start (the 8051's) and a clear of the codes close it again, so the check tests it
  again. The fuel-on limit (1123 lean) keeps the loop.
- **Its time** (DME-Sim's core): bank 3 8 bytes more (65,144: 392 free), bank 2's `.store_code` 25,936 (132 more);
  L2's longest as before (94.2 us on the 951, 96.3 on the 944 at the levels' cold part load), L1 28.5 us. The healthy
  drives the same bit for bit as on format 32's bank (both cars, cold and warm: sparks, injections, cycles, the log).

Format 34 (the actions' third step) gives no fuel in a turn the P28 is out of step. No byte of the image's table more,
and the map unit takes format 34.
- **Out of step** (`stepping.astray`, set at each reference by `at_step`): the reference off its place (a crank
  fault, `pair.faults` counted as before), or one with no tooth since the one before (`stepping.count`: a dead speed
  sensor, whose references the count's arithmetic otherwise finds in step). A reference in step with teeth since the
  one before ends it, and so does a count lost (`unsync`).
- **The references left out:** out of step and running (never in start mode), the next reference's AJMP is set to
  `Ref_Skip` after the phase has turned, as after a cut (`next_skips` 1, so the turn's first firing makes no pulse).
  The phase goes on from there once in step. `stepping.skips` counts them. Start mode's end (`pair_start_over`) leaves
  the next reference out too while out of step.
- **Its time** (DME-Sim's core): bank 3 192 bytes more (65,336: 200 free; `pair_start` as it was), bank 2 as it was;
  L0 three cycles longer at the 8051's start (2,483), its longest running as before (1,629 on the 951, 1,663 on the
  944), L1 and L2 as before. The healthy drives the same bit for bit as on format 33's bank (both cars, cold and warm).

Format 35 (the actions' fourth step) gives the control the NTCs' substitutes. The limits three words longer
(Cal_FaultSubCold, Cal_FaultSubWarm, Cal_FaultSubRise after Cal_FaultFullTicks), and the map unit takes format 35.
- **At once, at L0:** `map_unit_adc`, after making each byte the snoop gives the control, calls `substitute` for IN2
  (the intake air) and IN3 (the coolant): a raw code at or over Cal_FaultNtcOpen or at or under Cal_FaultNtcShort is
  replaced by faults.cpp's substitute (`fault_substitutes`). The slow work, the tick and start mode read only that
  byte; the checks read the raw codes (`snoop_codes`), so 1114 and 1125 are confirmed and healed as before.
- **Each tick, at L2:** faults.cpp's `substitutes`, from the tick's copy (a plausible code's byte its own): the intake
  air's last plausible byte this power-up, else Cal_FaultSubCold; the coolant's last plausible byte, else the intake
  air's first plausible byte this power-up, else Cal_FaultSubCold; while 1114 is present (its check confirmed, or
  loaded present at the start) and the engine runs, Cal_FaultSubRise more a tick (1/65536 of a byte) to
  Cal_FaultSubWarm, a base already over it kept, never falling back while the code stays implausible. Not on a tick
  run again (no checks there), so the rise is a little slower than its word gives.
- **Its time** (DME-Sim's core): bank 3 88 bytes more (65,424: 112 free), bank 2's `.store_code` 26,376 (440 more);
  the snoop's longest 4.19 us (4.00 before), L0's longest at the start and running as before; L1 as before; L2 0.4 us
  longer in the levels' drive (71.6 us on the 951, 69.7 on the 944), its longest at the cold part load as before
  (a tick run again). The healthy drives the same bit for bit as on format 34's bank (both cars, cold and warm).

Format 36 (the actions' fifth step) looks for 1112 where a stuck idle contact shows, and takes it open while 1112
stands. No byte of the image's table more, and the map unit takes format 36.
- **The check** (faults.cpp, L2): 1112's cause 1 is tested above the overrun's cut-off speed, Overrun_CutSpeed by
  coolant as task 11's cut takes it (its id the seventh byte of task 11's data, `FaultPlaces.cut_speed`, looked up each
  tick with `unit_map_value`), in place of Cal_FaultSwitchRpm, and on the contact's raw state (`contact`: IN6 within
  Cal_FaultIn6Band of both switches' level or the idle contact's), not the IdleSwitch bit its action clears.
- **The action:** while 1112 stands (its check confirmed) and the engine runs above that speed, L2 sets
  `fault_idle_open`, and task 15's switches (`tick_switches`) clear IdleSwitch by it in the next tick's job: no overrun
  cut while driving, the main maps off idle, the knock retard applied. Below the cut-off the contact as it reads. The
  8051's start and a clear of the codes end it.
- **Its time** (DME-Sim's core): bank 3 16 bytes more (65,440: 96 free), bank 2's `.store_code` 26,608 (232 more); L0
  and L1 as before; L2 1.3 us longer in the levels' drive (72.9 us on the 951, 71.0 on the 944), its longest at the
  cold part load as before (a tick run again). The healthy drives the same bit for bit as on format 35's bank.

Format 37 (the actions' sixth step) takes the MAP's uses off while 1132 stands and keeps both overboost guards at all
times where the guard is on the MAP. No byte of the image's table more, and the map unit takes format 37.
- **The MAP's uses off** while 1132 stands (`fault_map_off`, L2's each tick, the code confirmed): the MAP pulse's and
  the cut's gains 0 (`film_pulse_tick` through `film_gains`: task 18 gives no pulse and owes no cut, its filters kept),
  the filling correction's take 0 (`fill_tick`, from the reads' level again after it), lambda's loop and the trims on
  their speed and air limits alone (task 16's `lambda_load_open`, `trim_past`), and 1124's no-signal check on them too.
- **Both guards** (Cal_BoostGuardMap set: the 951): task 11's on the MAP at each firing as before, and L2's on the air
  each tick (`boost_air`: the air of a firing over Boost_MaxLoad by speed for Cal_BoostDelay's periods of
  Cal_BoostPeriod's ticks, from 0 at a tick under it and while starting). Its places come from task 11's data
  (Boost_MaxLoad's id, Cal_BoostDelay, Cal_BoostHyst) and task 12's (Cal_BoostPeriod) as the board starts
  (`FaultPlaces.max_load`, `boost_delay`, `boost_hyst`). It leaves `fault_boost_air`: bit 0 the air over its limit that
  long, on which task 11's `boost_guard` cuts at once; bit 1 the air over its release level (Boost_MaxLoad less
  Cal_BoostHyst), which holds task 11's cut, so the fuel comes back once both are at or below their release levels for
  Cal_BoostReleaseTime, or the throttle closes. While 1132 stands the MAP's guard is off, the air's alone (bit 2, the
  owner's of 2026-12-01: a MAP stuck high cut every open throttle): `boost_guard` takes the MAP as nothing, asking only
  past the MAP's limit and while cutting, so a healthy firing's job takes the cycles it took. Where the guard is on the
  air (the 944) nothing changes.
- **Its time** (DME-Sim's core): bank 3 32 bytes more (65,472: 64 free), bank 2's `.store_code` 27,108 (500 more); L0
  and L1 as before; L2 in the levels' drive 2.1 us longer on the 951 (75.0 us: the Boost_MaxLoad lookup each tick) and
  0.5 on the 944 (71.5), its longest at the cold part load 0.2 us at most. The healthy drives the same bit for bit in
  their sparks, injections and cycles as on format 36's bank; the 951's warm drive's log differs in two of 6,195
  frames, a byte each that its copy, taken after the checks, caught a moment later (Inj720Odd, InjTimeH).

Format 38 (the actions' last step) runs the load on speed-density from 1121's first sight, and judges the AFM's 5 V at
idle too. No byte of the image's table more: the image has a map more (Afm_SpeedDensity) and its id in task 18's data,
and the map unit takes format 38.
- **Speed-density** from 1121's first sight while 1132 isn't confirmed (`fault_afm_off`, L2's each tick, the code
  pending or present; with both, the AFM's flow kept): the air flow by speed x the MAP read (In5) from the image's 16 x
  16 table, in the AFM's units (Afm_Flow's g/min: the AFM's path's air, so that Fuel_AirTemp corrects it as the AFM's).
  L1's MAP job looks it up at each MAP read (`run_map` calls `fault_density_read`, bank 2) into `fault_density_flow`,
  and L2 once as it sets the flag; the load task takes it for the AFM's flow (`load_flow`, bank 2, which makes the AFM's
  by Afm_Flow otherwise). The filling correction is off meanwhile (`fill_tick`: the table's air is the cylinders'
  already). The table's id is the eighteenth byte of task 18's data (`FaultPlaces.density`, found as the board starts).
- **The AFM's 5 V** judged at idle too, as at part load (`sensors`, for a format 38 image with the table: `afm_actions`;
  older images at part load only), so that a dead AFM at idle is taken before the engine stalls.
- **Its time** (DME-Sim's core): bank 3 64 bytes less (65,408: 128 free: Afm_Airflow's arithmetic moved to bank 2 with
  the choice; a test in the load task itself cost 128 bytes of register spills), bank 2's `.store_code` 27,672 (564
  more). Healthy, L0 and L1 as before and L2 0.1 us longer; on speed-density L1 28.4 us at most, L2 79.5 us at most on
  the 944 (a tick run again after a firing's job; 68.3 without one). The healthy drives the same bit for bit in their
  sparks, injections and cycles as on format 37's bank; the 951's warm drive's log differs in two bytes of one frame in
  6,195.

Format 39 (DME-Sim's docs/Paired_Misfires.md, the owner's choices of 2026-11-23 and 24) detects misfires: each
firing's 180 degrees from 60 degrees after its TDC, timed from the teeth's stamps, against the one before. Fault codes
only (1171 to 1173): nothing acts on them. The image has two maps more (Misfire_Limit, Misfire_Air), the code table 22
long, the constants and the spacing's live copy; the map unit takes format 39.
- **The bus level** (`misfire_after`, called at the end of `tooth`, after its own work: its events, writes and L1's
  push keep their times, `tooth`'s code before the call as format 38's; not on the run whose `pair_after` plans the
  coil at once, after a sync or at the start, L0's longest, where the check is off anyway): in step, the tooth's slip,
  its period over 1.5 times the one before or under half (a tooth lost or one too many, or a stamp held back),
  counted, since the reference's tie leaves a count a tooth off in step and only the teeth show a window spanning
  other teeth than its count says; and from the window's edge tooth in each firing (Cal_MisfireEdge) four teeth's
  stamps summed (`misfire_tooth`), then the sum, the last tooth's count and the firing's letter into a ring of 8 edges
  (`misfire_ring`, in bank 2: bank 3 has no room). `knock_start` moved to bank 2 for the room (a start's work: the
  owner's rule of 2026-11-22).
- **L2** (`misfire.cpp`, bank 2, from `faults_tick` on a tick not run again): the edges written as the tick's counts
  were taken (`fault_counts`, interrupts held off: a slip in their windows is in the counts); each pair of edges a
  firing's teeth apart a window, four times T; with six in a row the newest firing's LU = (4 (t_n - t_n-1) - (t_n -
  t_n-4)) x 16384 / t_n less its pair's spacing, over Misfire_Limit a misfire at its letter (own values 9Bh and 9Ch).
  Checked once Cal_MisfireSettle firings in a row could be: the faults' 2 s, running, no slip, crank fault, sync or
  missing reference since the last tick, no turn cut or left out, in step, FuelCut and BoostCut clear, the air of a
  firing at Misfire_Air or over, and the trend over the four windows before within Cal_MisfireTrend and the limit (an
  acceleration's end lifts the next firings' LU as a misfire's). No division: the LU and the trend compared as
  products. Misfire_Air and Misfire_Limit looked up only for a firing that could be checked, again when the speed has
  moved by 1/32 or the air by 1/16.
- **The codes** (`misfires` in faults.cpp): a window of Cal_MisfireWindow revolutions, tested if half its firings were
  checked; a place over Cal_MisfireRate of its firings checked, 1171 (A or D) or 1172 (B or C) seen, its cause the
  place, and 1173 with both pairs over; tested clean otherwise. Confirmed and healed by windows (their confirm and
  heal times in the code table, 2 and 4). A table before format 39 has 19 codes (`FAULT_CHECKS_31`); the key takes the
  table's own, so the memory starts empty at format 39.
- **The spacing** (the store's fourth kind, STORE_SPACING): in the overrun cut (FuelCut with the idle contact closed,
  in step), from Cal_MisfireSettle firings into it, each pair's LU summed; at Cal_MisfireLearn firings each pair's
  mean is its spacing, in use at once and stored by the minute's rule; learnt again at each overrun. Its key the
  CRC-32 of its layout, the teeth a firing and the edge's tooth; its live copy at the table's place (4 bytes).
  store_clear=spacing clears it (all includes it).
- **The table** adds the constants' address (Cal_MisfireEdge, Cal_MisfireSettle, Cal_MisfireLearn, a spare,
  Cal_MisfireWindow, Cal_MisfireRate, Cal_MisfireTrend), Misfire_Limit's and Misfire_Air's ids and the live copy's
  address at u+210 to u+215.
- **For the PC:** `pair_misfire` (the firings checked, the misfires, the windows ended), `pair_spacing` (the spacings
  learnt, each pair's spacing, the edges lost); Misfire A to D are the log's.
- **Its time** (DME-Sim's core): bank 3 65,208 bytes (328 free: `misfire_after` 84, `misfire_tooth` 112, 16 in
  `tooth`, and `knock_start`'s 416 to bank 2), bank 2's `.store_code` 31,488 (3,816 more, `knock_start` among them),
  `.store` 3,984 (236 more). L0's longest running as before (6.03 us on the 951, 6.16 on the 944), after a sync 11.93
  us (11.90 without format 39's part; held to 12); `misfire_after` about 40 cycles a tooth, `misfire_tooth` about 30
  more at the window's four teeth. L2 about 1.2 us a tick and 1.1 to 1.4 us a firing timed (3 to 5 us a tick, 2.65
  firings a tick at 7,000 rpm); its longest at the cold part load still a tick run again, where the check doesn't run
  (98.6 us on the 951, 94.3 on the 944: the log's four bytes more), without one 96.9 and 91.8 us (89.5 and 83.5 on
  format 38's bank). The healthy drives (DME-Sim's, as format 38's were checked) the same bit for bit as on format
  38's bank until L0's few more cycles a tooth move some later work across a microsecond (a spark 2 us off, or a pulse
  10 to 12 us short, 102 to 205 s into each of the four drives); from there each run is its own, alike in sum
  (DME-Sim's misfires the same, or 820 against 816 on the 951 warm; the mean pulse, lambda, work and advance within
  0.01%). A trial without L0's part matched format 38's bit for bit.

## How it works

- `map_window` (map_unit.pio; pio1's state machine 2, comms_clock's, which only FEATURE_CLOCK builds
  load) pushes A0-A7 of each read of the window's page once the read is over, so an answer never
  changes a byte the 8051 is reading, shifted up a bit; and of each read of page 0, with a 1 below:
  0000h is the 8051's start, the rest go to the snoop (its vectors). It runs from start-up; while
  the unit is off its y holds no page. It takes the pins 26 ns after /OE falls: margin only, the
  DME having /CE grounded and the address out long before /PSEN falls.
- Its interrupt (priority 0, above USB and the timers) runs on core 0 from the unit's bank and calls
  nothing outside it (its files are built with no loop patterns and no jump tables, whose helpers
  are in flash). A pick or a send fills the page with the next answer, the last send looks the map
  up (or works the task out) and fills the page with its value, and the value's read (or a start)
  copies the page as written back. A fill takes about 105 cycles; the interrupt's own times are
  under Measured. The levels (`pair_control` on SPARE_IRQ_0, `pair_tick` on SPARE_IRQ_1) run from
  the bank too, under the same rules; DME-Sim runs them with the bus level's interrupts breaking in,
  and L1 into L2.
- The PC reads and writes the image as it wrote it: the page is kept for it (the shadow), and a
  commit writes that. While the unit is on, the PC's bytes for the page reach the 8051 once the page
  is as written again (after the next lookup, or the 8051's start).
- The main stack is 1,536 bytes in these builds; the comms window's queue moved to the unit's bank
  to make room. With 640, as in the stock builds, a parameter's answer in the USB callback with an
  interrupt on top ran past the stack into TinyUSB's state, and USB stopped; the deepest since has
  been 716 bytes.
- The store (store.cpp; DME-Sim's docs/Paired_Fuel_Learning.md, steps 1 and 2) keeps what the P28
  learns in its flash across power cycles: eight 4 KiB sectors just below the image (1E7000h on the
  P28), a record a 256-byte page (kind, layout, length, sequence, key, CRC-32, the data; the page's
  last word the commit, programmed to 0 once the record's program has ended). Its code and data are
  in bank 2 beside what it keeps (`.store_code`, copied by map_unit_init; bank 3 has no room). Its
  kinds: format 24's knock maps, each pair's lower, a byte a point; format 30's fuel trims, a word a
  point; format 31's fault memory as it stands (a confirmation's record soon, 10 s after its last). L2 looks once a second at a part of each kind (its parts in turn, one look a tick) that
  changed since its record (a minute at least between a kind's records), copies the kind a part a
  tick and posts it; thread mode (map_unit_update) programs it and reads it back, then the commit,
  with only USB's, the comms window's and the SDK's timer's interrupts held off by their enable bits
  (core 1 and the levels run on from RAM), then writes the kind's live copy in the image (format
  30). With four pages left in a sector it erases the next one (copying forward a kind's newest
  record there first). The unit's start loads each kind's newest committed record whose CRC holds
  and whose key matches the image (the knock maps': their axes and layout; the trims': their axes
  and the steady fuel's maps and constants); a torn one is skipped, so the one before it stands; and
  writes the live copy from what it loaded. The board's start reads the flash's JEDEC ID.
- An erase or a program takes the flash off the bus, so nothing may run flash code meanwhile.
  Core 1's ROM loop is in RAM; each start of core 1 (the ROM loop, a bench) waits 10 us for it to
  leave the SDK's start, which is in flash; the store's writes wait while map_task's bench (from
  flash) runs. The bus bench's 8051 part is in bank 2 (`.board_code`, copied by map_unit_init), so
  that it runs on through an erase. store_bench times the flash's erase and program on the sector
  below the store's (1E6000h on the P28: nothing else uses it), with the bus bench or a log session
  running (DME-Sim's BoardCheck `--store-bench`); store_irqs lists core 0's enabled interrupts
  whose handler is in flash, all of which the store's writes must hold off.
- The store's erase and program are its own (`.board_code`): the SDK's sequence on the RP2040 (the
  boot ROM's connect, exit XIP, erase or program, then boot2 back to XIP, the QSPI pads kept)
  without the XIP cache's flush at the end. After a flush the cache is cold, and the flash code
  that runs next with the interrupts off (the SDK's and TinyUSB's critical sections in the main
  loop) held the unit's interrupt off for up to ~10 us: beside the bus bench, the SDK's functions
  made 84 of 200,000 answers late, and a flush alone (store_flush, three ways) 89 to 145 in 1,000
  flushes. The store reads its sectors past the cache (13000000h on) once its start's scan is
  done, so nothing it reads is stale; the cache is enabled and the chip select's forcing cleared,
  as the ROM's flush would. With them, 20 cycles beside the bus bench: none wrong, late or lost;
  an erase 17.1 ms, a page 1.6 ms (the owner's Puya P25Q16SH).

## Parameters

| Name           | Set               | Get                                                       |
|----------------|-------------------|-----------------------------------------------------------|
| map_unit       |                   | off, or the maps and the window                           |
| map_counts     |                   | the lookups made and the starts seen                      |
| map_lookup     | id,first[,second] | the value and its cycles                                  |
| map_bench      | id                | every input: the values' CRC-32, cycles least, mean, most |
| map_task       | id                | a task's cases (core 1): running, then CRC-32 and cycles  |
| map_bus        | n                 | the bus bench: n lookups, then done, wrong, late, lost    |
| map_bus_cycles |                   | its times from each read's end, by kind: mean and most    |
| map_cycles     |                   | the interrupt's own times by kind since start             |
| map_probe      | address           | one read: the pins, map_window's place, reads answered    |
| map_stack      |                   | how much of the main stack has never been used            |
| store          |                   | records, erases, faults, the next sequence, kinds loaded  |
| store_flash    |                   | the flash's JEDEC ID, the longest program and erase (us)  |
| store_clear    | a kind, or all    | the kinds asked to clear and not yet cleared (or none)    |
| store_bench    | n (1 to 1000)     | running, then cycles, faults, erase most, mean, program's |
| store_flush    | n,way (0 to 2)    | flushes done, the way, cycles most and mean               |
| store_irqs     |                   | enabled interrupts, those with flash handlers, SysTick's  |

store_clear's kinds are cleared at L2's next tick, the engine running or not, each with a neutral record
written at once: knock the knock maps, trims (format 30) the fuel trims, faults (format 31) the fault
memory (empty but its counts, the clears one more), spacing (format 39) the misfire check's spacing (none
till an overrun learns it again), all every kind. Its answer is the words of the kinds still to clear
("knock", "trims", "faults", "spacing", in that order) or "none". store_bench erases the
sector below the store's (and checks it blank), then programs its 16 pages (each read back), n times, an
operation a pass of the main loop after the store's own work, then erases it once more; its times are in
us. store_flush, a diagnostic, flushes the XIP cache alone: way 0 as the ROM's flush (FLUSH read back),
1 with STAT polled, 2 with the XIP block left untouched for 10 us (and the flushes not done by then
counted).

The kinds: a pick or a send before the last; the last send (the lookup); the page as written again
(the value's read, or a start). The bus bench and the probe make reads on the board itself, through
the GPIO input overrides (`bus_bench.cpp`, shared with the snoop's): no pin is driven and the data
buffer is held off, but the board serves no 8051 meanwhile. Core 1 plays the 8051, reading as
coproc_maps' routine does: each read 465 ns long, one every 8 us, 20 us between lookups, and one
lookup in 64 broken off after its pick (and, one time in two, an input) by a read of 0000h. A task
(format 3) it asks as coproc_slow's Co_Task does, its inputs at random: its first output read 12 us
after its last input, each output checked against the task worked out on core 1. map_task takes a
task's cases as DME-Sim's UnitTasks.Cases does: every value of each input byte (a byte of bits 00h
and FFh), then each of those bits alone over the first other input's range; beyond 2^18 of those,
2^18 at random instead: each input in turn from xorshift32's next (from 2545F491h), its low byte,
or with bit 8 set one of the edges 00h, 01h, 40h, 7Fh, 80h, 81h, FEh and FFh by bits 9-11, so that
a value a path turns on (Fuel_Time's Handover 80h) comes often. Times are in cycles of the 270 MHz
clock. An answer is 35 characters at most (a packet's payload).

## Measured

A POG (RP2040 at 270 MHz) with coproc_maps' images, 2026-11-06, by DME-Sim's
`tools/coproc_maps/BoardCheck`:

- Every map at every input (467,712 lookups an image) gives MapUnit.Lookup's value, both cars.
- A lookup takes 127 cycles (0.47 us) on one axis, 147 at most; 238 (0.88 us) on two, 287 (1.06
  us) at most.
- The bus bench, the 951's image, with the snoop running: 200,000 lookups (and 3,125 broken off by a
  start) with USB quiet, then as many with the PC reading the image throughout: none wrong, none
  late, none lost.

| From the end of the 8051's read to the answer | Mean    | Most, USB quiet | Most, USB busy |
|-----------------------------------------------|---------|-----------------|----------------|
| A pick's, or a send's before the last         | 1.01 us | 5.60 us         | 2.21 us        |
| The last send's (the lookup)                  | 1.47 us | 3.07 us         | 2.62 us        |
| The page as written again (value, start)      | 1.23 us | 5.73 us         | 2.93 us        |

The 8051 reads 7.5 us after a pick or a send ends, and 19.5 us or more after the value. The
interrupt itself takes 0.76 us (0.81 at most) for a pick or a send, 1.23 us (1.77) for the lookup
and 0.96 us to put the page back; the rest is the time to reach it (core 0 finishing what it was
doing) and to see the answer (the bench's core 1 polls for it). The most is a few runs' outliers
(the same build has given 2.2 to 5.6 us); before the snoop, 4.2 to 4.4 us. The unit saw one start
more than the benches made in one run: with no DME on its pins the board's inputs float, and a read
of 0000h can appear outside the benches.

The tasks (e7406ca, coproc_slow's 951 image, 2026-11-06): each task's outputs at each of its cases
(map_task) have the CRC-32 of rom_lean's routine's. A task takes 265 to 308 cycles (Slow_WarmUp), 420
to 552 (Slow_Fuel), 628 to 726 (Main_Ign) and 311 to 350 (Slow_Charge). On the bus bench, with the
tasks among the maps: 200,000 requests, USB quiet and busy, none wrong, late or lost; the last send's
answer (a lookup's or a task's) 1.65 us on average, 4.4 us at most, and the interrupt itself 3.66 us at
most (a task's 12 us before the 8051 reads its first output).

The advance's tasks too (coproc_advance's 951 image, 2026-11-06): each of the six tasks' outputs at
its cases (task 4's 2^18 at random) have the CRC-32 of rom_lean's routine's. Task 4 takes 413 to 579
cycles, task 5 312 to 353. The bus bench, all six tasks among the maps: 200,000 requests, none wrong,
late or lost; the answers' times as before. (A first run counted task 5's outputs wrong: its output
is its input's byte, and the bench sent the byte it had worked the output into; it sends the inputs
it chose now.)

The pulse's time too (f9356d6, coproc_time's 951 image): all seven tasks have rom_lean's CRCs (the
random cases now with edge values), task 6 taking 453 to 883 cycles. The bus bench, all seven tasks
among the maps: 200,000 requests, none wrong, late or lost; the last send's answer 5.7 us at most.

The load too (31bb5ba, coproc_load's 951 image): all eight tasks have rom_lean's CRCs, task 7 taking
310 to 393 cycles. The bus bench, all eight tasks among the maps: 200,000 requests, none wrong, late
or lost; the last send's answer 5.8 us at most. A pick's or a send's answer took 6.6 us once with
USB busy (the 8051 reads 7.5 us after), the interrupt itself 0.82 us of it at most.

A P28 (the owner's "p28", on USB, not in a DME) with this build (6c9f510), 2026-11-14, by DME-Sim's
BoardCheck, which runs the same benches on DME-Sim's core from the same unit bank:

- rom_pair's 951 image (format 23): every map's `map_bench` CRC (43 maps) and every task's
  `map_task` CRC (16 tasks, up to 262,144 cases) DME-Sim's. The cycles, the board's less DME-Sim's:
  the maps' least 0 to +1, mean -3 to +2, most -7 to +5 (more where core 1's reads of the image's
  bank meet the lookup's; fewer at the SIO, whose loads take a cycle where DME-Sim counts 2); the
  tasks' -17 to 0 (core 1 runs them with the ROM loop stopped).
- coproc_maps' 951 image, the POG's run repeated: the same values; a lookup 159 cycles on average on
  one axis, 178 at most, 268 and 316 on two (the POG's build: 127, 147, 238, 287; DME-Sim's core
  gives this build's within 5 cycles: the factor form's lookup now behind the format's dispatch).
  The bus bench, 200,000 lookups with USB quiet and as many busy: none wrong, late or lost; the
  read's end to the answer 1.10, 1.70 and 1.25 us on average, 6.46 us at most; the interrupt itself
  0.86, 1.48 and 1.04 us. No read the benches didn't make (6,250 starts, theirs).
- The log: a session in mode `log` while `map_probe` made an 8051's page-0 fetches at rest (its
  start, the pins' and the stop's marks, 48 pings): 12 frames over USB, byte for byte those of
  DME-Sim's core given the same reads; `pair_tick` 48 ticks, the longest 30 us from its ping;
  `pair_events` 3 jobs, 47 us; `map_stack` 732 of 1,536 bytes never used.
- A commit with the unit on (rom_pair's, no answer pending in its page): after the restart the
  board served the image as written.

## Open

- Run it on a P28 in the DME.
- The log's packets from a running 8051 (over USB so far with `map_probe`'s pings only).
- The tasks on a P28 in a DME (run on the benches only).
- A commit with an answer pending in the window's page (the shadow to flash).
- `map_bench` and `map_lookup` take inputs 0-255, so the P28's own 16-bit axes are benched at their
  low ends; `bench_map` loops 256 x 256 for any index byte over 1 (the 40h of a word map too).
- `bench_task` clears its places with the SDK's memset, in flash (DME-Sim's BoardCheck maps one of
  its own there). `map_unit` counts the maps before the first task, so format 15's map 58 shows as
  a task.
- The bus bench leaves the ROM's bank unread; in a car core 1 reads it every 7 cycles (with the bus
  priority), slowing the unit's fills and copies of the page a little. map_bench runs with core 1
  serving, so its times are a car's.
- `picorom()` takes one define after the config: the 100ns builds have never had
  FEATURE_STABLE_ADDRESS (upstream's too). The map builds pass theirs as one list.
- The stock builds' 640-byte stack may be short as well: by the compiler's figures, a parameter's
  snprintf in the USB callback is about 540 bytes deep before an interrupt comes on top.
- `build_time` is set when CMake configures, so a rebuild keeps the time before.
