# Autonomous Maze-Solving Robot (eebot)

HCS12 assembly firmware that lets an **eebot** mobile robot follow a line through a maze it has never seen, learn which branch is correct at every junction, and then drive itself back out without a wrong turn.

<img src="images/eebot.jpg" alt="The eebot robot, with its LCD on top and the line-sensing guider board underneath" width="700">

- **Robot:** eebot (two-wheel drive, line-sensing guider, front and rear bumpers, LCD)
- **Microcontroller:** NXP/Freescale MC9S12C32 (HCS12)
- **Language / tools:** HCS12 assembly, CodeWarrior

## How it works

The main loop reads the sensors, runs the routine for the current state, and updates the LCD about 18 times a second. Motor PWM, timing, and wheel counting run in interrupts.

```mermaid
stateDiagram-v2
    [*] --> START
    START --> ARMED: calibrated, front bumper tapped
    ARMED --> FOLLOW: bumper released
    FOLLOW --> CREEP: junction detected
    CREEP --> TURN: left or right chosen
    CREEP --> FOLLOW: straight chosen
    TURN --> FOLLOW: new line found
    FOLLOW --> BACKUP: front bumper hit (dead end)
    BACKUP --> UTURN
    FOLLOW --> UTURN: rear bumper tapped (destination)
    UTURN --> FOLLOW: back on the line
    FOLLOW --> LOST: line lost
    LOST --> FOLLOW: line found
    LOST --> LOSTBK: not found in time
    LOSTBK --> STOP: exploring
    LOSTBK --> DONE: returning, back at start
    DONE --> ARMED: bumper tapped, run again
```

*Simplified: the main paths between the 11 states. Error timeouts are left out.*

### Solving the maze

1. **Explore.** At a new junction the robot tries straight first, then left, then right. It saves the heading it arrived on, the heading it left on, and the other option.
2. **Recover from dead ends.** When the front bumper hits a block, the robot backs up, spins 180 degrees, and follows the line back to the junction. It takes the other branch and records that one as correct.
3. **Return.** Tapping the rear bumper marks the destination. The robot turns around and works back through its saved junctions to the start.
4. **Run it again.** Placed back at the start, it can repeat the maze using what it learned, with no wrong turns.

Directions are stored as headings (N, E, S, W = 0 to 3), so every turn is simple modulo-4 arithmetic. The maze memory holds up to 12 junctions.

### Sensing and control

| Part | What it does |
|---|---|
| **Guider** | Reads five light-sensor channels through the A/D converter, averaging four samples each |
| **Calibration** | Learns a separate threshold for each sensor during an 8-second sweep across the line, and rejects the result if contrast is too low |
| **Steering** | Uses the line-tracking sensor pair with a dead band, gentle corrections, and hard corrections |
| **Turning** | Spins until the sensors find the new line, instead of relying on a timed angle |
| **Motors** | 50 Hz software PWM from a 1 ms output-compare interrupt |
| **Wheel counters** | Input-capture interrupts measure how far to drive over a junction, with a timed fallback if the counts look unreliable |
| **LCD** | Shows the state, battery voltage, heading, junction count, learned path, and live sensor readings |

## Running it

1. Open `Project.mcp` in CodeWarrior, build, and load it onto the eebot through the HCS12 Serial Monitor.
2. Tap the **rear** bumper, then slide the robot slowly side to side across the line for 8 seconds.
3. Put the robot on the start line. When the LCD shows `D`, tap the **front** bumper to start.
4. When it reaches the destination, tap the **rear** bumper to send it back.

If the LCD shows `?`, calibration didn't see enough contrast, so repeat step 2. Speeds, times, and sensor limits are grouped under `TUNING` at the top of `main.asm`.

## Files

| Path | Contents |
|---|---|
| `Sources/main.asm` | The full program |
| `Sources/derivative.inc` | Includes the MC9S12C32 register definitions |
| `Project.mcp`, `cmd/`, `prm/`, `*.ini` | CodeWarrior project and debugger settings |

## Credits

Written by Amir Farsijani. The guider-reading routines are based on the eebot read-guider example program, and the binary-to-BCD and BCD-to-ASCII routines are by P. Hiscocks. Both are marked in the source.
