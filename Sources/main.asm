;*****************************************************************
;* Autonomous Maze-Solving Robot                                 *
;* main.asm  (eebot, MC9S12C32)                                  *
;*                                                               *
;* The eebot follows the guide line into the maze. At every      *
;* junction it picks a branch (straight first, else left). If    *
;* that branch ends at a block (front bumper), it backs up a     *
;* little, makes a 180 degree U-turn, follows the line back to   *
;* the same junction and takes the other branch - and remembers  *
;* that the other branch is the correct one. When the operator   *
;* taps the REAR bumper at the forward destination, the robot    *
;* turns around and drives back out of the maze, taking the      *
;* learned branch at every junction.                             *
;*                                                               *
;* Running it:                                                   *
;*  1. Load the program, put the robot on the maze board on the  *
;*     start line.                                               *
;*  2. Tap the REAR bumper: it learns the sensors for 8 s (last  *
;*     LCD character '-'). Slide the robot slowly sideways back  *
;*     and forth across the line (don't lift it) so every sensor *
;*     passes over tape and over white.                          *
;*  3. After 8 s the last character shows:                       *
;*       ? = not enough difference seen: tap REAR, slide again   *
;*       d = learned, but it does not see the line right now     *
;*       D = ready                                               *
;*  4. Put the robot on the start line. When it shows D, tap the *
;*     FRONT bumper. It starts 0.5 s after release. (If it stays *
;*     d on the line, tap REAR and learn again.)                 *
;*  5. At the forward destination tap the REAR bumper.           *
;*  6. Back at the start it shows DONE. (Optional: turn it       *
;*     around, put it back at START, tap a bumper - it runs the  *
;*     maze again using what it learned, no wrong turns.)        *
;*                                                               *
;* LCD while running (16 x 2):                                   *
;*   Row 1: SSSSSSS bb.bV eMH*                                   *
;*          state name, battery voltage, e = encoders used for   *
;*          junction positioning, M = X (exploring) or R         *
;*          (returning), H = heading N/E/S/W, * = alive blink    *
;*   Row 2: n:dddddddd ABCDb                                     *
;*          n = junction count, d = learned direction at         *
;*          junction 1..8, ABCD = guider sensors over the line,  *
;*          b = bumper pressed (F / R)                           *
;*                                                               *
;* Program structure (dispatcher state machine):                 *
;*   MAIN: read guider -> threshold -> bumpers -> run the state  *
;*         routine -> update LCD -> repeat (about 18 per sec).   *
;*   Interrupts: timer overflow (23 Hz clock + alive LED),       *
;*         channel 2 output compare (1 kHz motor PWM tick),      *
;*         channel 0/1 input capture (wheel rotation counters).  *
;*                                                               *
;* eebot hardware used:                                          *
;*   LCD (4-bit): PB7..PB4 -> DB7..DB4, PJ6 -> RS, PJ7 -> E      *
;*   Bumpers:     PORTAD0 bit 2 = bow, bit 3 = stern (0=pressed) *
;*   Motors:      PT5 = starboard on/off, PT4 = port on/off      *
;*                PA1 = starboard dir,    PA0 = port dir (1=rev) *
;*   Guider:      PA4..PA2 = sensor select, PA5 = LED enable,    *
;*                sensor voltage on AN1                          *
;*   Rotation counters: PT0 (starboard), PT1 (port)              *
;*   Battery:     AN0           Alive LED: PT6                   *
;*                                                               *
;* Author:    Amir Farsijani                                     *
;*****************************************************************

; export symbols
            XDEF Entry, _Startup  ; export 'Entry' symbol
            ABSENTRY Entry        ; for absolute assembly: mark
                                  ; this as application entry point

; Include derivative-specific definitions
            INCLUDE 'derivative.inc'

;*****************************************************************
;* TUNING - the values most likely to need adjusting             *
;*****************************************************************
; Motor power, in 1/20ths (20 = always on, 14 = 70 %)
FWD_DUTY    EQU  20               ; line following / creeping
SPIN_DUTY   EQU  20               ; turning on the spot
REV_DUTY    EQU  20               ; backing up
VEER_DUTY   EQU  6                ; inner wheel for a gentle correction

; Times, in timer overflow ticks (23 ticks = 1 second)
T_CREEP     EQU  10               ; drive past a junction so the wheels
                                  ;  are over it (used when the rotation
                                  ;  counters are not working)
T_CREEP_MAX EQU  25               ; safety limit when counting wheel turns
T_BACKUP    EQU  9                ; back away from a block before the 180
                                  ;  (keep it short: with a short dead
                                  ;  end the junction is close behind)
T_LOST      EQU  14                ; search straight ahead for a lost line
T_SPIN_MIN  EQU  7                ; spin at least this long before
                                  ;  looking for the new line
T_TURN_MAX  EQU  138               ; give up a 90 deg turn after 4 s
T_UTURN_MAX EQU  161              ; give up a 180 deg turn after 6 s
T_BLANK     EQU  3                ; ignore junctions just after a turn
T_ARM       EQU  12               ; start 0.5 s after the bumper release

; Wheel rotation counters (about 5 mm per count per wheel)
USE_ENC     EQU  1                ; 1 = use them if they work, 0 = never
C_CREEP     EQU  12               ; counts per wheel to creep (~6 cm)
ENC_MIN     EQU  20               ; counts needed to trust the counters

; Guider
SENSOR_DLY  EQU  200              ; 200 x 50 us = 10 ms LED/CdS settle
LINE_DB     EQU  $0C              ; E-F dead band (+/- around centre)
LINE_DB2    EQU  $30              ; E-F error for a hard correction
                                  ;  (these two are only used before
                                  ;  learning; learning sets them from
                                  ;  the E-F range seen: hard = 3/8 and
                                  ;  dead band = 3/32 of the range)
MIN_DB      EQU  4                ; smallest learned dead band
MIN_DB2     EQU  8                ; smallest learned hard-correction error
LOST_LIMIT  EQU  10               ; scans with no line before LOST
T_LEARN     EQU  184              ; learn the sensors for 8 s after the
                                  ;  rear bumper tap in START
DEF_THRESH  EQU  $70              ; threshold before learning
DEF_POL     EQU  0                ; default: 0 = dark line on light floor
                                  ;          1 = light line on dark floor
DEF_CENTER  EQU  $80              ; E-F centre before learning
MIN_CONTRAST EQU $0C              ; tape/white difference each of A,B,
                                  ;  C,D must show to accept learning
EF_SWAP     EQU  0                ; set to 1 if the robot steers AWAY
                                  ;  from the line instead of onto it

;*****************************************************************
;* Equates section                                               *
;*****************************************************************
; LCD
LCD_DAT     EQU  PORTB            ; LCD data port, bits PB7,...,PB0
LCD_CNTR    EQU  PTJ              ; LCD control port, bits PJ7(E),PJ6(RS)
LCD_E       EQU  $80              ; LCD E-signal pin  (PJ7)
LCD_RS      EQU  $40              ; LCD RS-signal pin (PJ6)

; Bumpers (PORTAD0, bit = 0 when pressed)
FWD_BUMP    EQU  %00000100        ; bit 2: bow (front) bumper
REAR_BUMP   EQU  %00001000        ; bit 3: stern (rear) bumper
BOTH_BUMP   EQU  %00001100

; Motors
STAR_SPD    EQU  %00100000        ; PTT PT5: starboard motor on
PORT_SPD    EQU  %00010000        ; PTT PT4: port motor on
BOTH_SPD    EQU  %00110000
NOT_SPD     EQU  %11001111
ALIVE_LED   EQU  %01000000        ; PTT PT6: alive LED
STAR_DIR    EQU  %00000010        ; PORTA PA1: starboard reverse
PORT_DIR    EQU  %00000001        ; PORTA PA0: port reverse
BOTH_DIR    EQU  %00000011

; Guider
GUIDER_LED  EQU  %00100000        ; PORTA PA5: enable guider LEDs
GUIDER_BITS EQU  %00111100        ; PORTA PA5..PA2

; Guider sensor bits in SENSOR_BITS (1 = sensor is over the line)
BIT_BOW     EQU  %00000001        ; A
BIT_PORT    EQU  %00000010        ; B
BIT_MID     EQU  %00000100        ; C
BIT_STBD    EQU  %00001000        ; D
BIT_AC      EQU  %00000101        ; A or C (line ahead / under robot)
BIT_BD      EQU  %00001010        ; B or D (line off to a side)
BIT_ABCD    EQU  %00001111

; Branches seen at a junction (J_OPTS)
OPT_L       EQU  %00000001
OPT_S       EQU  %00000010
OPT_R       EQU  %00000100
OPT_LR      EQU  %00000101        ; both sides

; Headings (clockwise order, so a right turn adds 1)
NORTH       EQU  0
EAST        EQU  1
SOUTH       EQU  2
WEST        EQU  3

; Turns = (new heading - old heading) AND 3
TURN_S      EQU  0                ; straight
TURN_R      EQU  1                ; right
TURN_U      EQU  2                ; about turn
TURN_L      EQU  3                ; left

; Navigation modes
MODE_EXPL   EQU  0                ; exploring / learning (forward run)
MODE_RET    EQU  1                ; returning to the start

MAX_JUNC    EQU  12               ; size of the maze memory

; Timer
PWM_TICK    EQU  1500             ; 1 ms at 1.5 MHz (24 MHz / 16)
PWM_STEPS   EQU  20               ; PWM period = 20 ms (50 Hz)

; States
ST_START    EQU  0                ; wait for a bumper, calibrate
ST_ARMED    EQU  1                ; wait for bumper release
ST_FOLLOW   EQU  2                ; follow the line
ST_CREEP    EQU  3                ; drive over a junction
ST_TURN     EQU  4                ; 90 degree turn onto a branch
ST_BACKUP   EQU  5                ; back away from a block
ST_UTURN    EQU  6                ; 180 degree turn
ST_LOST     EQU  7                ; line lost: search ahead
ST_LOSTBK   EQU  8                ; line lost: come back
ST_STOP     EQU  9                ; stopped, waiting for operator
ST_DONE     EQU  10               ; back at the start
NUM_STATES  EQU  12

;*****************************************************************
;* Variable section (RAM $3800-$3FFF on the eebot)               *
;*****************************************************************
            ORG  $3850            ; start of the variables
TOF_COUNTER DS.B 1                ; incremented at 23 Hz by TOF_ISR
CRNT_STATE  DS.B 1                ; current state
NAV_MODE    DS.B 1                ; MODE_EXPL or MODE_RET
HEADING     DS.B 1                ; NORTH, EAST, SOUTH or WEST
JUNC_NUM    DS.B 1                ; junction count on the current path
JUNC_KNOWN  DS.B 1                ; junctions with a stored decision
BACKTRACK   DS.B 1                ; 1 = heading back to junction JUNC_NUM
                                  ;  after finding a dead end
TURN_DIR    DS.B 1                ; TURN_L or TURN_R for the TURN state
J_OPTS      DS.B 1                ; branches seen at this junction
T_START     DS.B 1                ; TOF_COUNTER when the timed action began
BLANK_T0    DS.B 1                ; TOF_COUNTER when the blanking began
BLANKING    DS.B 1                ; 1 = junction detection is switched off
LOST_CNT    DS.B 1                ; scans in a row with no line seen
OFF_CNT     DS.B 1                ; scans in a row off the line (spins)
SPIN_PHASE  DS.B 1                ; 0 = leaving old line, 1 = finding new
U_SPIN      DS.B 1                ; spin direction for a 180 at a junction
UT_DIR      DS.B 1                ; spin direction for the U-TURN state
UT_ZONE     DS.B 1                ; E-F zone meaning "not square yet"
                                  ;  (TURN_L / TURN_R, 0 = not allowed)
REAR_FLAG   DS.B 1                ; 1 = rear bumper was tapped
DUTY_PORT   DS.B 1                ; port motor on-time, 0..PWM_STEPS
DUTY_STAR   DS.B 1                ; starboard motor on-time, 0..PWM_STEPS
PWM_CNT     DS.B 1                ; PWM step counter
LAST_SIDE   DS.B 1                ; side the line was last seen on:
                                  ;  0 = port (left), 1 = starboard
ENC_STAR    DS.W 1                ; starboard wheel counts since reset
ENC_PORT    DS.W 1                ; port wheel counts since reset
ENC_NOISY   DS.B 1                ; 1 = counters changed while stopped
ENC_MARK    DS.W 1                ; counts at the start of a wait
CREEP_MARK  DS.W 1                ; counts at the start of a creep

; Maze memory. Entry n-1 belongs to junction n (in the order the
; junctions are met on the forward run).
MAZE_IN     DS.B MAX_JUNC         ; heading when first arriving
MAZE_DIR    DS.B MAX_JUNC         ; heading to leave by (the solution)
MAZE_ALT    DS.B MAX_JUNC         ; heading of the other branch

; Guider readings - same order as the read-guider program
SENSOR_LINE DS.B 1                ; E-F line tracker
SENSOR_BOW  DS.B 1                ; A
SENSOR_PORT DS.B 1                ; B
SENSOR_MID  DS.B 1                ; C
SENSOR_STBD DS.B 1                ; D
SENSOR_NUM  DS.B 1                ; loop count in READ_SENSORS
SENSOR_IDX  DS.B 1                ; sensor being read (0 = LINE..4 = STBD)
SENSOR_BITS DS.B 1                ; thresholded pattern (BIT_xxx)
TEMP        DS.B 1                ; scratch for SELECT_SENSOR

; Calibration
THR_A       DS.B 1                ; learned threshold of A
THR_B       DS.B 1                ;  B   (keep THR_A..THR_D together
THR_C       DS.B 1                ;  C    and in this order)
THR_D       DS.B 1                ;  D
CAL_MIN     DS.B 5                ; lowest reading of LINE,A,B,C,D
CAL_MAX     DS.B 5                ; highest (must follow CAL_MIN)
CAL_LEARN   DS.B 1                ; 1 = learning the sensors now
CAL_RDY     DS.B 1                ; 1 = learned OK and sitting on the line
LINE_POL    DS.B 1                ; 0 = dark line, 1 = light line
CAL_OK      DS.B 1                ; 1 = learned values accepted
LINE_CTR    DS.B 1                ; E-F reading when centred
EF_DB       DS.B 1                ; E-F dead band (learned)
EF_DB2      DS.B 1                ; E-F error for a hard turn (learned)
LINE_HI     DS.B 1                ; LINE_CTR + EF_DB
LINE_LO     DS.B 1                ; LINE_CTR - EF_DB
LINE_HI2    DS.B 1                ; LINE_CTR + EF_DB2
LINE_LO2    DS.B 1                ; LINE_CTR - EF_DB2

; LCD shadow buffers
TOP_LINE    DS.B 16               ; row 1
            DS.B 1                ;  null terminator
BOT_LINE    DS.B 16               ; row 2
            DS.B 1                ;  null terminator

; BCD buffer used by int2BCD and BCD2ASC (battery voltage display)
TEN_THOUS   DS.B 1                ; 10,000 digit
THOUSANDS   DS.B 1                ;  1,000 digit
HUNDREDS    DS.B 1                ;    100 digit
TENS        DS.B 1                ;     10 digit
UNITS       DS.B 1                ;      1 digit
BCD_SPARE   DS.B 2                ; extra space (cleared by int2BCD)
NO_BLANK    DS.B 1                ; used in 'leading zero' blanking

;*****************************************************************
;* Code section                                                  *
;*****************************************************************
            ORG  $4000            ; where the code starts
Entry:
_Startup:
            LDS  #$4000           ; initialize the stack pointer

            BCLR PTT,#%01110000   ; motors and alive LED off
            BCLR PORTA,#%00111111 ; motors forward, guider LEDs off
            BSET DDRA,#%00111111  ; PA5..PA0 outputs (guider, motor dir)
            BSET DDRT,#%01110000  ; PT6..PT4 outputs (LED, motor on/off)
            BCLR DDRT,#%00000011  ; PT1, PT0 inputs (rotation counters)
            BCLR DDRAD,#$FF       ; PORTAD inputs (bumpers, A/D)

            JSR  initAD           ; A/D converter and bumper inputs
            JSR  initLCD          ; LCD
            JSR  clrLCD           ; clear LCD & home cursor
            JSR  INIT_VARS        ; variables and maze memory
            JSR  INIT_TIMER       ; TOF clock, motor PWM, wheel counters
            CLI                   ; enable interrupts

MAIN        JSR  READ_SENSORS     ; read the 5 guider sensors (~50 ms)
            JSR  SENSE_PATTERN    ; which of A,B,C,D are over the line
            JSR  CHK_BUMPERS      ; remember a rear bumper tap
            LDAA CRNT_STATE       ; run the routine of the current state
            JSR  DISPATCHER       ;       -"-
            JSR  UPDT_DISPL       ; update the LCD
            JMP  MAIN             ; loop forever

;*****************************************************************
;* Constant tables (stored with the code)                        *
;*****************************************************************
STATE_TABLE DC.W START_ST         ; state routines, in state number order
            DC.W ARMED_ST
            DC.W FOLLOW_ST
            DC.W CREEP_ST
            DC.W TURN_ST
            DC.W BACKUP_ST
            DC.W UTURN_ST
            DC.W LOST_ST
            DC.W LOSTBK_ST
            DC.W STOP_ST
            DC.W DONE_ST

STATE_NAMES DC.B "START  ",0      ; 8 bytes per state name,
            DC.B "GO...  ",0      ;  in state number order
            DC.B "FOLLOW ",0
            DC.B "JUNCT  ",0
            DC.B "TURN   ",0
            DC.B "BACKUP ",0
            DC.B "U-TURN ",0
            DC.B "SEARCH ",0
            DC.B "SRCHBK ",0
            DC.B "STOPPED",0
            DC.B "DONE   ",0

DIR_TABLE   DC.B "NESW"           ; heading letters
HEX_TABLE   DC.B "0123456789ABCDEF"

; Guider multiplexer codes (PA4..PA2) for SENSOR_LINE, BOW, PORT,
; MID, STBD - from the read-guider example (000 = E-F, 001 = A ...)
SEL_TABLE   DC.B 0,1,2,3,4

; Order the sensors are read in (0 = LINE, 1 = BOW ... 4 = STBD).
; The E-F line tracker is read last so it is freshest for steering.
RD_ORDER    DC.B 1,2,3,4,0

;*****************************************************************
;* Subroutine section                                            *
;*****************************************************************

;*****************************************************************
;* DISPATCHER                                                    *
;* Calls the routine of the current state through STATE_TABLE.   *
;* Passed:   current state in A                                  *
;* Returns:  nothing.  Clobbers: everything                      *
;*****************************************************************
DISPATCHER  CMPA #NUM_STATES      ; a state that does not exist?
            BLO  DP_OK
            JSR  INIT_STOP        ;  then stop safely
            RTS
DP_OK       TAB                   ; D = 2 x state = offset into the
            CLRA                  ;  table of 16-bit addresses
            LSLD                  ;       -"-
            LDX  #STATE_TABLE     ; call the state routine
            JSR  [D,X]            ;       -"-
            RTS

;*****************************************************************
;* START state                                                   *
;* Rear bumper: forget the old readings and learn the lowest and *
;* highest reading of every sensor for T_LEARN (operator slides  *
;* the robot across the line). Then the values are frozen.       *
;* Front bumper: go - only when learned OK AND the robot sees    *
;* the line right now with A or C, not B or D (LCD shows D).     *
;*****************************************************************
START_ST    BRSET PORTAD0,#REAR_BUMP,SS_NO_REAR ; rear bumper pressed?
            JSR  CAL_RESET        ;  yes: forget the old readings,
            JSR  TIMER_START      ;   (re)start the learning time
            MOVB #1,CAL_LEARN     ;       -"-
            RTS
SS_NO_REAR  TST  CAL_LEARN        ; learning?
            BEQ  SS_CAL
            JSR  TIMER_ELAPSED    ;  yes: time up?
            CMPA #T_LEARN
            BHS  SS_FREEZE
            JSR  CAL_TRACK        ;   no: lowest/highest of each sensor
            BRA  SS_CAL
SS_FREEZE   CLR  CAL_LEARN        ;   yes: stop learning (values frozen)
SS_CAL      JSR  CALIBRATE        ; thresholds and E-F centre
            CLR  CAL_RDY          ; ready = not learning, learned OK,
            TST  CAL_LEARN        ;  and now A or C sees the line and
            BNE  SS_GO            ;  B and D do not (robot is on the
            TST  CAL_OK           ;  start line and the learned values
            BEQ  SS_GO            ;  really work)
            LDAA SENSOR_BITS
            BITA #BIT_PORT+BIT_STBD
            BNE  SS_GO
            BITA #BIT_BOW+BIT_MID
            BEQ  SS_GO
            MOVB #1,CAL_RDY
SS_GO       BRSET PORTAD0,#FWD_BUMP,SS_EXIT ; front bumper pressed?
            TST  CAL_RDY          ;  yes: ready (LCD shows D)?
            BEQ  SS_EXIT          ;   no: ignore it
            JSR  INIT_ARMED       ;   yes: wait for the release, go
SS_EXIT     RTS

;*****************************************************************
;* ARMED state                                                   *
;* Waits until no bumper has been pressed for T_ARM, so the hand *
;* is clear and the bumper switch has stopped bouncing. Also     *
;* checks that the wheel counters stay still while stopped.      *
;*****************************************************************
ARMED_ST    JSR  ANY_BUMPER       ; still pressed?
            BEQ  AR_RELEASED
            JSR  TIMER_START      ;  yes: restart the wait
            JSR  ENC_SUM          ;  and the counter check
            STD  ENC_MARK         ;       -"-
            RTS
AR_RELEASED JSR  TIMER_ELAPSED    ; released long enough?
            CMPA #T_ARM
            BLO  AR_EXIT          ;  no: keep waiting
            JSR  ENC_SUM          ; did the counters move while the
            SUBD ENC_MARK         ;  robot was standing still?
            CPD  #3
            BLO  AR_GO
            MOVB #1,ENC_NOISY     ;  yes: do not trust them
AR_GO       CLR  REAR_FLAG        ; forget the start press
            JSR  INIT_FOLLOW      ; and go
AR_EXIT     RTS

;*****************************************************************
;* FOLLOW state                                                  *
;* Algorithm:                                                    *
;*   If FWD_BUMP: the branch ends at a block -> DEAD_END         *
;*   Else if the rear bumper was tapped -> DESTINATION           *
;*   Else if A or C, and B or D, see the line -> junction: CREEP *
;*   Else steer along the line; if the line has been gone for    *
;*     3 scans -> LOST                                           *
;*****************************************************************
FOLLOW_ST   BRSET PORTAD0,#FWD_BUMP,FO_NO_FBUMP ; front bumper?
            JSR  DEAD_END         ;  yes: blocked branch
            RTS
FO_NO_FBUMP TST  REAR_FLAG        ; rear bumper tapped?
            BEQ  FO_NO_RBUMP
            JSR  DESTINATION      ;  yes: forward destination reached
            RTS
FO_NO_RBUMP JSR  UPDATE_BLANK     ; junction detection allowed yet?
            TST  BLANKING
            BNE  FO_STEER         ;  not yet
            JSR  AT_JUNCTION      ; at a junction?
            BEQ  FO_STEER
            JSR  INIT_CREEP       ;  yes: drive over it
            RTS
FO_STEER    JSR  STEER            ; follow the line
            LDAA LOST_CNT         ; line gone for too long?
            CMPA #LOST_LIMIT
            BLO  FO_EXIT
            JSR  INIT_LOST        ;  yes: search for it
FO_EXIT     RTS

;*****************************************************************
;* CREEP state                                                   *
;* Drives over the junction until the wheels are over it (by    *
;* wheel counts, or by time if the counters do not work). Keeps  *
;* gently tracking the line while C is still on it. Collects     *
;* which branches exist:                                         *
;*   left / right: B / D saw a line at any time                  *
;*   straight:     A (the front sensor) sees a line in the       *
;*                 second half (C may still be over a T's bar)   *
;* Then DECIDE picks the branch.                                 *
;*****************************************************************
CREEP_ST    BRSET PORTAD0,#FWD_BUMP,CR_NO_BUMP ; front bumper?
            JSR  DEAD_END         ;  yes: blocked branch
            RTS
CR_NO_BUMP  JSR  CREEP_FLAGS      ; side branches still in view?
            LDAA SENSOR_BITS      ; C still over the line?
            BITA #BIT_MID
            BEQ  CR_STRAIGHT
            JSR  EF_GENTLE        ;  yes: keep tracking it
            BRA  CR_PROGRESS
CR_STRAIGHT JSR  M_FWD            ;  no: straight on
CR_PROGRESS JSR  CREEP_PROGRESS   ; A = 0, 1 (half way) or 2 (done)
            CMPA #1
            BLO  CR_EXIT          ; first half: nothing more to do
            PSHA
            LDAA SENSOR_BITS      ; line straight ahead?
            BITA #BIT_BOW
            BEQ  CR_NO_S
            BSET J_OPTS,#OPT_S    ;  yes: straight branch exists
CR_NO_S     PULA
            CMPA #2               ; over the junction?
            BLO  CR_EXIT
            JSR  DECIDE           ;  yes: choose and start the turn
CR_EXIT     RTS

;*****************************************************************
;* TURN state                                                    *
;* Spinning toward the chosen branch until the guider finds it.  *
;*****************************************************************
TURN_ST     JSR  TIMER_ELAPSED    ; turning for too long?
            CMPA #T_TURN_MAX
            BHS  TS_GIVEUP
            JSR  SPIN_SEARCH      ; found the new line?
            BEQ  TS_EXIT
            JSR  INIT_FOLLOW      ;  yes: follow it
            RTS
TS_GIVEUP   JSR  INIT_STOP
TS_EXIT     RTS

;*****************************************************************
;* BACKUP state                                                  *
;* Reversing away from the block, then the 180 degree turn.      *
;*****************************************************************
BACKUP_ST   JSR  TIMER_ELAPSED
            CMPA #T_BACKUP
            BLO  BK_EXIT
            JSR  INIT_UTURN
BK_EXIT     RTS

;*****************************************************************
;* U-TURN state                                                  *
;* Spinning (the way UT_DIR says) until the guider is back over  *
;* the line.                                                     *
;* After a dead end (BACKTRACK = 1) the junction may be just     *
;* ahead, so the robot must be square to the line when it gets   *
;* there. While it is still short of square, the line is under   *
;* E-F on the side it is spinning toward (UT_ZONE); it keeps     *
;* spinning until E-F leaves that zone (centred or just past) or *
;* for at most 4 scans. Then it looks for the junction at once   *
;* (no blanking).                                                *
;*****************************************************************
UTURN_ST    JSR  TIMER_ELAPSED    ; turning for too long?
            CMPA #T_UTURN_MAX
            BHS  UT_GIVEUP
            LDAA SPIN_PHASE       ; squaring up after a dead end?
            CMPA #2
            BEQ  UT_SQUARE
            JSR  SPIN_SEARCH      ; back on the line?
            BEQ  UT_EXIT
            TST  BACKTRACK        ;  yes: back from a dead end?
            BEQ  UT_FOLLOW        ;   no: just follow it
            MOVB #2,SPIN_PHASE    ;   yes: square up first
            CLR  OFF_CNT          ;    (OFF_CNT counts the scans)
            JSR  EF_SIDE          ;    Z = 1: a HIGH reading means the
            BNE  UT_STAR_LO       ;     line is to starboard
            LDAB #1               ;    B = zone "line to starboard"
            BRA  UT_ZDIR
UT_STAR_LO  LDAB #2
UT_ZDIR     LDAA UT_DIR           ;    spinning right: short of square
            CMPA #TURN_R          ;     while the line is to starboard
            BEQ  UT_ZSET
            EORB #3               ;    spinning left: to port
UT_ZSET     STAB UT_ZONE
            JSR  EF_ZONE          ;    already square (or past)?
            CMPA UT_ZONE
            BNE  UT_BT_DONE
            RTS                   ;    no: keep spinning
UT_SQUARE   INC  OFF_CNT          ; squaring up: at most 4 scans
            LDAA OFF_CNT
            CMPA #4
            BHS  UT_BT_DONE
            JSR  EF_ZONE          ; still short of square?
            CMPA UT_ZONE
            BEQ  UT_EXIT          ;  yes: keep spinning
UT_BT_DONE  JSR  INIT_FOLLOW      ; follow the line; the junction may
            CLR  BLANKING         ;  be close: look for it at once
            RTS
UT_FOLLOW   JSR  INIT_FOLLOW
            RTS
UT_GIVEUP   JSR  INIT_STOP
UT_EXIT     RTS

;*****************************************************************
;* LOST state                                                    *
;* No line under the guider: drive straight ahead for T_LOST.    *
;* (A dead-end line may stop short of its block.)                *
;*****************************************************************
LOST_ST     BRSET PORTAD0,#FWD_BUMP,LS_NO_BUMP ; front bumper?
            JSR  DEAD_END         ;  yes: blocked branch
            RTS
LS_NO_BUMP  TST  REAR_FLAG        ; rear bumper tapped?
            BEQ  LS_NO_REAR
            JSR  DESTINATION
            RTS
LS_NO_REAR  LDAA SENSOR_BITS      ; line found again?
            BITA #BIT_ABCD
            BEQ  LS_TIME
            JSR  INIT_FOLLOW      ;  yes: follow it
            RTS
LS_TIME     JSR  TIMER_ELAPSED    ; searched long enough?
            CMPA #T_LOST
            BLO  LS_EXIT
            JSR  INIT_LOSTBK      ;  yes: go back to the end of the line
LS_EXIT     RTS

;*****************************************************************
;* LOST-BACK state                                               *
;* Reverse for T_LOST to the place the line ended, then stop.    *
;* Returning: this is the start of the maze -> DONE.             *
;* Exploring: wait (normally the forward destination - the       *
;*            operator taps the rear bumper).                    *
;*****************************************************************
LOSTBK_ST   JSR  TIMER_ELAPSED
            CMPA #T_LOST
            BLO  LB_EXIT
            LDAA NAV_MODE
            CMPA #MODE_RET
            BNE  LB_STOP
            JSR  INIT_DONE
            RTS
LB_STOP     JSR  INIT_STOP
LB_EXIT     RTS

;*****************************************************************
;* STOP state                                                    *
;* Motors off. Rear bumper (exploring) = destination reached.    *
;* Front bumper = carry on following the line.                   *
;*****************************************************************
STOP_ST     TST  REAR_FLAG        ; rear bumper tapped?
            BEQ  SP_NO_REAR
            JSR  DESTINATION
            RTS
SP_NO_REAR  BRSET PORTAD0,#FWD_BUMP,SP_EXIT ; front bumper?
            JSR  INIT_ARMED       ;  yes: continue after the release
SP_EXIT     RTS

;*****************************************************************
;* DONE state                                                    *
;* Back at the start. A bumper press starts a new forward run    *
;* that uses the learned maze (robot must be put back at START). *
;*****************************************************************
DONE_ST     JSR  ANY_BUMPER
            BEQ  DN_EXIT
            MOVB #MODE_EXPL,NAV_MODE
            CLR  JUNC_NUM
            CLR  BACKTRACK
            MOVB #EAST,HEADING
            JSR  INIT_ARMED
DN_EXIT     RTS

;*****************************************************************
;* State initialization routines                                 *
;* Each sets the motors for the new state, starts its timer if   *
;* it has one, and changes CRNT_STATE.                           *
;*****************************************************************
INIT_ARMED  JSR  M_STOP
            JSR  TIMER_START
            JSR  ENC_SUM
            STD  ENC_MARK
            MOVB #ST_ARMED,CRNT_STATE
            RTS

INIT_FOLLOW JSR  M_FWD            ; straight ahead
            CLR  LOST_CNT
            MOVB #1,BLANKING      ; no junctions for T_BLANK
            MOVB TOF_COUNTER,BLANK_T0
            MOVB #ST_FOLLOW,CRNT_STATE
            RTS

INIT_CREEP  CLR  J_OPTS           ; no branches seen yet
            JSR  CREEP_FLAGS      ; note the side branch just seen
            JSR  ENC_SUM          ; mark the wheel counts
            STD  CREEP_MARK
            JSR  M_FWD            ; straight ahead
            JSR  TIMER_START
            MOVB #ST_CREEP,CRNT_STATE
            RTS

INIT_TURN   LDAA TURN_DIR         ; spin toward the chosen branch
            CMPA #TURN_L
            BNE  IT_RIGHT
            JSR  M_SPIN_L
            BRA  IT_COMMON
IT_RIGHT    JSR  M_SPIN_R
IT_COMMON   JSR  SPIN_START
            MOVB #ST_TURN,CRNT_STATE
            RTS

INIT_BACKUP JSR  M_REV
            JSR  TIMER_START
            MOVB #ST_BACKUP,CRNT_STATE
            RTS

INIT_UTURN  LDAA UT_DIR           ; 180: spin the way UT_DIR says
            CMPA #TURN_L
            BNE  IU_RIGHT
            JSR  M_SPIN_L
            BRA  IU_COMMON
IU_RIGHT    JSR  M_SPIN_R
IU_COMMON   JSR  SPIN_START
            MOVB #ST_UTURN,CRNT_STATE
            RTS

INIT_LOST   JSR  M_FWD
            JSR  TIMER_START
            MOVB #ST_LOST,CRNT_STATE
            RTS

INIT_LOSTBK JSR  M_REV
            JSR  TIMER_START
            MOVB #ST_LOSTBK,CRNT_STATE
            RTS

INIT_STOP   JSR  M_STOP
            MOVB #ST_STOP,CRNT_STATE
            RTS

INIT_DONE   JSR  M_STOP
            MOVB #ST_DONE,CRNT_STATE
            RTS

;*****************************************************************
;* Maze navigation (the "learning" part)                         *
;*                                                               *
;* Directions are kept as headings N=0, E=1, S=2, W=3. The robot *
;* starts facing EAST. A right turn adds 1, a left turn adds 3   *
;* (= -1), an about turn adds 2 (all AND 3).                     *
;*                                                               *
;* For junction n the maze memory holds:                         *
;*   MAZE_IN  = heading when the robot first arrived             *
;*   MAZE_DIR = heading it left by  (the correct one, once a     *
;*              dead end has been found on the other branch)     *
;*   MAZE_ALT = heading of the other branch                      *
;*                                                               *
;* Forward run, new junction: JUNC_NUM+1, try straight (else     *
;*   left); the other branch goes into MAZE_ALT.                 *
;* Every junction detection is counted, in both directions.      *
;* Dead end: BACKTRACK = 1, back up a little and make a 180 (it  *
;*   spins away from the junction's side branch - see UT_AWAY),  *
;*   then follow the line back to the junction facing forward.   *
;*   There, swap MAZE_DIR and MAZE_ALT and turn to the new       *
;*   MAZE_DIR (90 degrees or straight on).                       *
;* Return run: at each junction leave by MAZE_IN + 2 (back the   *
;*   way we first came in) and count JUNC_NUM down.              *
;*****************************************************************

;*****************************************************************
;* DEAD_END: front bumper hit a block                            *
;*****************************************************************
DEAD_END    LDAA NAV_MODE         ; returning?
            CMPA #MODE_RET
            BNE  DE_EXPLORE
            JSR  INIT_DONE        ;  yes: hit the start box - finished
            RTS
DE_EXPLORE  TST  JUNC_NUM         ; any junction behind us?
            BEQ  DE_NO_JUNC
            MOVB #1,BACKTRACK     ;  yes: that branch was wrong,
            JSR  UT_AWAY          ;  spin away from its side branch
            BRA  DE_TURN
DE_NO_JUNC  MOVB #TURN_R,UT_DIR   ;  no: spin clockwise
DE_TURN     LDAA HEADING          ; turn around: we will face the
            ADDA #TURN_U          ;  other way
            ANDA #3
            STAA HEADING
            JSR  INIT_BACKUP      ; back up a little, then 180
            RTS

;*****************************************************************
;* UT_AWAY: spin direction for the 180 at a dead end             *
;* Spin away from the junction's side branch, so a short dead    *
;* end does not stop the spin on that branch. Junction JUNC_NUM  *
;* has the line we came in on (heading MAZE_IN + 2 from it), the *
;* other branch MAZE_ALT and this dead end (HEADING). The one of *
;* the first two that is not straight behind us is the side one. *
;* Passed: HEADING = heading of the dead end (before the 180)    *
;* Returns: UT_DIR = TURN_L or TURN_R                            *
;*****************************************************************
UT_AWAY     LDX  #MAZE_IN-1       ; X -> this junction's MAZE_IN
            LDAB JUNC_NUM
            ABX
            LDAA 0,X              ; went straight on into the dead end
            SUBA HEADING          ;  (came in on the same heading)?
            ANDA #3
            BNE  UA_IN
            LDAA 2*MAX_JUNC,X     ;  yes: side branch = MAZE_ALT
            BRA  UA_SIDE
UA_IN       LDAA 0,X              ;  no: side branch = the line we
            ADDA #TURN_U          ;   came in on
UA_SIDE     SUBA HEADING          ; which side of us is it on?
            ANDA #3
            LDAB #TURN_L          ;  on the right: spin left
            CMPA #TURN_R
            BEQ  UA_SET
            LDAB #TURN_R          ;  else spin right
UA_SET      STAB UT_DIR
            RTS

;*****************************************************************
;* DESTINATION: operator tapped the rear bumper                  *
;*****************************************************************
DESTINATION CLR  REAR_FLAG
            MOVB #MODE_RET,NAV_MODE ; now going home
            CLR  BACKTRACK
            LDAA HEADING          ; about turn
            ADDA #TURN_U
            ANDA #3
            STAA HEADING
            MOVB #TURN_R,UT_DIR   ; spin clockwise
            JSR  INIT_UTURN
            RTS

;*****************************************************************
;* DECIDE: end of the creep - choose the branch and start it     *
;* Every junction detection counts as a junction (in both        *
;* directions), so the junction count always matches on the way  *
;* back.                                                         *
;* Passed: J_OPTS (OPT_L, OPT_S, OPT_R)                          *
;*****************************************************************
DECIDE      LDAA NAV_MODE         ; returning?
            CMPA #MODE_RET
            BNE  DC_EXPLORE
            JSR  RETURN_CHOICE    ;  yes: A = turn
            BRA  DC_GO
DC_EXPLORE  JSR  EXPLORE_CHOICE   ;  no:  A = turn
DC_GO       JSR  DO_TURN
            RTS

;*****************************************************************
;* EXPLORE_CHOICE                                                *
;* Returns: A = turn to make at this junction                    *
;*****************************************************************
EXPLORE_CHOICE TST BACKTRACK      ; back from a dead end?
            BEQ  EC_NEW
            CLR  BACKTRACK        ;  yes: this is junction JUNC_NUM again
            LDX  #MAZE_IN-1       ;  X -> this junction's MAZE_IN entry
            LDAB JUNC_NUM
            ABX
            LDAA MAX_JUNC,X       ;  swap MAZE_DIR and MAZE_ALT:
            LDAB 2*MAX_JUNC,X     ;   the other branch is the solution
            STAB MAX_JUNC,X
            STAA 2*MAX_JUNC,X
            LDAA 0,X              ;  if a 180 is needed, spin away from
            ADDA #TURN_U          ;   the line we first came in on:
            JSR  TURN_TO          ;   A = 1 if it is on the right
            LDAB #TURN_R
            CMPA #TURN_R
            BNE  EC_UDIR
            LDAB #TURN_L
EC_UDIR     STAB U_SPIN
            LDAA MAX_JUNC,X       ;  A = turn to the new MAZE_DIR
            JSR  TURN_TO
            RTS
EC_NEW      LDAA JUNC_NUM         ; a new junction
            CMPA #MAX_JUNC        ; memory full?
            BHS  EC_FULL
            INCA
            STAA JUNC_NUM
            CMPA JUNC_KNOWN       ; seen on an earlier run?
            BHI  EC_LEARN
            LDX  #MAZE_DIR-1      ;  yes: use the learned heading
            LDAB JUNC_NUM
            ABX
            LDAA 0,X
            JSR  TURN_TO
            RTS
EC_LEARN    STAA JUNC_KNOWN       ; first visit: pick branches
            JSR  PICK_BRANCHES    ;  A = first try, B = other branch
            LDX  #MAZE_IN-1       ;  X -> MAZE_IN entry
            PSHB
            LDAB JUNC_NUM
            ABX
            PULB
            MOVB HEADING,0,X      ;  MAZE_IN  = arrival heading
            PSHA
            ADDA HEADING
            ANDA #3
            STAA MAX_JUNC,X       ;  MAZE_DIR = heading after first try
            ADDB HEADING
            ANDB #3
            STAB 2*MAX_JUNC,X     ;  MAZE_ALT = heading of other branch
            PULA                  ;  A = turn for the first try
            RTS
EC_FULL     JSR  PICK_BRANCHES    ; no room left: just explore
            RTS

;*****************************************************************
;* PICK_BRANCHES: the two branches of a junction, in the order   *
;* to try them: straight, then left, then right.                 *
;* If only ONE side branch was seen, the straight line was       *
;* probably missed (a T seen from its stem always shows both     *
;* sides), so it is tried as the second branch.                  *
;* Passed:  J_OPTS.  Returns: A = first turn, B = other turn     *
;*****************************************************************
PICK_BRANCHES LDAA J_OPTS
            BITA #OPT_S           ; straight available?
            BEQ  PB_NO_S
            LDAB #TURN_R          ;  yes: try straight first,
            BITA #OPT_L           ;  the other one is left or right
            BEQ  PB_S_FIRST
            LDAB #TURN_L
PB_S_FIRST  LDAA #TURN_S
            RTS
PB_NO_S     ANDA #OPT_LR          ; no straight: both sides seen?
            CMPA #OPT_LR
            BNE  PB_ONE_SIDE
            LDAA #TURN_L          ;  yes (T junction): left, then right
            LDAB #TURN_R
            RTS
PB_ONE_SIDE LDAB #TURN_S          ;  no: that side first, straight other
            CMPA #OPT_L
            BNE  PB_RIGHT
            LDAA #TURN_L
            RTS
PB_RIGHT    LDAA #TURN_R
            RTS

;*****************************************************************
;* RETURN_CHOICE                                                 *
;* Returns: A = turn that leads back the way we first came in    *
;*****************************************************************
RETURN_CHOICE LDAA JUNC_NUM       ; any junctions left?
            BEQ  RC_NONE
            LDX  #MAZE_IN-1       ; X -> MAZE_IN entry
            LDAB JUNC_NUM
            ABX
            LDAA 0,X              ; arrival heading of the forward run
            ADDA #TURN_U          ;  reversed
            DEC  JUNC_NUM         ; one junction fewer to go
            JSR  TURN_TO          ; A = turn
            RTS
RC_NONE     JSR  PICK_BRANCHES    ; unexpected junction: straight/left
            RTS                   ;  (A = first choice)

;*****************************************************************
;* TURN_TO: A = heading wanted -> A = turn (TURN_S/R/U/L)        *
;*****************************************************************
TURN_TO     SUBA HEADING
            ANDA #3
            RTS

;*****************************************************************
;* DO_TURN: make the turn in A (TURN_S, TURN_R, TURN_L, TURN_U)  *
;* Updates HEADING and starts FOLLOW or TURN. A 180 is only made *
;* when backtracking set U_SPIN (its spin direction); any other  *
;* 180 becomes straight on.                                      *
;*****************************************************************
DO_TURN     CMPA #TURN_U          ; a 180?
            BNE  DT_OK
            TST  U_SPIN           ;  allowed?
            BNE  DT_OK
            LDAA #TURN_S          ;  no: straight on
DT_OK       PSHA
            ADDA HEADING          ; new heading
            ANDA #3
            STAA HEADING
            PULA
            CMPA #TURN_S
            BNE  DT_SPIN
            CLR  U_SPIN
            JSR  INIT_FOLLOW      ; straight on
            RTS
DT_SPIN     CMPA #TURN_U          ; spin direction: U_SPIN for a 180,
            BNE  DT_90            ;  else the turn itself (L or R)
            LDAA U_SPIN
DT_90       STAA TURN_DIR
            CLR  U_SPIN
            JSR  INIT_TURN
            RTS

;*****************************************************************
;* CREEP_FLAGS: B / D over a line -> left / right branch exists  *
;*****************************************************************
CREEP_FLAGS LDAA SENSOR_BITS
            BITA #BIT_PORT
            BEQ  CF_NOT_L
            BSET J_OPTS,#OPT_L
CF_NOT_L    BITA #BIT_STBD
            BEQ  CF_EXIT
            BSET J_OPTS,#OPT_R
CF_EXIT     RTS

;*****************************************************************
;* CREEP_PROGRESS                                                *
;* Returns A = 0 (first half), 1 (second half), 2 (finished).    *
;* Uses the wheel counters if they work, else the time T_CREEP.  *
;*****************************************************************
CREEP_PROGRESS JSR ENC_VALID      ; counters usable?
            BEQ  CP_TIME
            JSR  TIMER_ELAPSED    ; safety limit
            CMPA #T_CREEP_MAX
            BHS  CP_DONE
            JSR  ENC_SUM          ; D = counts (both wheels) since start
            SUBD CREEP_MARK
            CPD  #2*C_CREEP
            BHS  CP_DONE
            CPD  #C_CREEP
            BHS  CP_HALF
            BRA  CP_FIRST
CP_TIME     JSR  TIMER_ELAPSED
            CMPA #T_CREEP
            BHS  CP_DONE
            CMPA #T_CREEP/2
            BHS  CP_HALF
CP_FIRST    CLRA
            RTS
CP_HALF     LDAA #1
            RTS
CP_DONE     LDAA #2
            RTS

;*****************************************************************
;* SPIN_START / SPIN_SEARCH                                      *
;* Used by the 90 and 180 degree turns, so that no turning angle *
;* has to be timed:                                              *
;*   phase 0: wait until A and C have been off the line for 2    *
;*            scans (and at least T_SPIN_MIN) - left the old line*
;*   phase 1: wait until A or C sees a line - the new line       *
;* SPIN_SEARCH returns A = 1 (Z = 0) when the new line is found. *
;*****************************************************************
SPIN_START  JSR  TIMER_START
            CLR  OFF_CNT
            CLR  SPIN_PHASE
            RTS

SPIN_SEARCH TST  SPIN_PHASE
            BNE  SH_PHASE1
            LDAA SENSOR_BITS      ; phase 0: still on the old line?
            BITA #BIT_AC
            BEQ  SH_OFF
            CLR  OFF_CNT          ;  yes
            BRA  SH_NO
SH_OFF      INC  OFF_CNT          ;  no: off for 2 scans and long enough?
            LDAA OFF_CNT
            CMPA #2
            BLO  SH_NO
            JSR  TIMER_ELAPSED
            CMPA #T_SPIN_MIN
            BLO  SH_NO
            MOVB #1,SPIN_PHASE    ;  yes: now look for the new line
            BRA  SH_NO
SH_PHASE1   LDAA SENSOR_BITS      ; phase 1: A or C on a line?
            BITA #BIT_AC
            BEQ  SH_NO
            LDAA #1               ;  yes: found it
            RTS
SH_NO       CLRA
            RTS

;*****************************************************************
;* AT_JUNCTION                                                   *
;* A junction is when the line is under/ahead of the robot (A or *
;* C) and also off to a side (B or D). B and D are 3.4 cm from C *
;* so a single straight or curved line cannot cover both.        *
;* Returns: A = 1 (Z = 0) at a junction, else A = 0 (Z = 1)      *
;*****************************************************************
AT_JUNCTION LDAA SENSOR_BITS
            BITA #BIT_AC
            BEQ  AJ_NO
            BITA #BIT_BD
            BEQ  AJ_NO
            LDAA #1
            RTS
AJ_NO       CLRA
            RTS

;*****************************************************************
;* UPDATE_BLANK: end the junction blanking after T_BLANK         *
;*****************************************************************
UPDATE_BLANK TST BLANKING
            BEQ  UB_EXIT
            LDAA TOF_COUNTER
            SUBA BLANK_T0
            CMPA #T_BLANK
            BLO  UB_EXIT
            CLR  BLANKING
UB_EXIT     RTS

;*****************************************************************
;* STEER: line following                                         *
;*   A or C on the line: steer with the E-F line tracker         *
;*   only B on a line:   hard turn to port                       *
;*   only D on a line:   hard turn to starboard                  *
;*   nothing:            hard turn toward the side the line was  *
;*                       last seen on, and count LOST_CNT        *
;*****************************************************************
STEER       LDAA SENSOR_BITS
            BITA #BIT_AC
            BEQ  SR_NO_AC
            CLR  LOST_CNT
            JSR  EF_STEER
            RTS
SR_NO_AC    BITA #BIT_PORT
            BEQ  SR_NO_B
            CLR  LOST_CNT
            CLR  LAST_SIDE
            JSR  M_HARD_L
            RTS
SR_NO_B     BITA #BIT_STBD
            BEQ  SR_LOST
            CLR  LOST_CNT
            MOVB #1,LAST_SIDE
            JSR  M_HARD_R
            RTS
SR_LOST     INC  LOST_CNT
            TST  LAST_SIDE
            BNE  SR_LOST_R
            JSR  M_HARD_L
            RTS
SR_LOST_R   JSR  M_HARD_R
            RTS

;*****************************************************************
;* EF_STEER: steer with the E-F line tracker                     *
;* E (port) is the top of the divider. Dark line: reading goes   *
;* UP when the line moves under F (starboard) -> steer to        *
;* starboard. A light line reverses this (LINE_POL), and so does *
;* EF_SWAP. Small error -> gentle veer, large error -> hard turn.*
;*****************************************************************
EF_STEER    LDAA SENSOR_LINE      ; far off centre?
            CMPA LINE_HI2
            BHI  EF_HARD_HI
            CMPA LINE_LO2
            BLO  EF_HARD_LO
            JSR  EF_GENTLE        ;  no: gentle steering
            RTS
EF_HARD_HI  JSR  EF_SIDE          ; reading high: which way?
            BNE  EF_HARD_L
EF_HARD_R   MOVB #1,LAST_SIDE
            JSR  M_HARD_R
            RTS
EF_HARD_LO  JSR  EF_SIDE          ; reading low: the other way
            BNE  EF_HARD_R
EF_HARD_L   CLR  LAST_SIDE
            JSR  M_HARD_L
            RTS

;*****************************************************************
;* EF_GENTLE: E-F steering with gentle corrections only          *
;* (also used while creeping over a junction)                    *
;*****************************************************************
EF_GENTLE   LDAA SENSOR_LINE
            CMPA LINE_HI          ; above the dead band?
            BHI  EG_HIGH
            CMPA LINE_LO          ; below the dead band?
            BLO  EG_LOW
            JSR  M_FWD            ; centred: straight
            RTS
EG_HIGH     JSR  EF_SIDE          ; reading high: which way?
            BNE  EG_LEFT
EG_RIGHT    MOVB #1,LAST_SIDE
            JSR  M_VEER_R
            RTS
EG_LOW      JSR  EF_SIDE          ; reading low: the other way
            BNE  EG_RIGHT
EG_LEFT     CLR  LAST_SIDE
            JSR  M_VEER_L
            RTS

;*****************************************************************
;* EF_ZONE: where the E-F reading is                             *
;* Returns: A = 0 (Z = 1) inside the dead band (line centred),   *
;*          A = 1 above it, A = 2 below it (Z = 0)               *
;*****************************************************************
EF_ZONE     LDAA SENSOR_LINE
            CMPA LINE_HI
            BHI  EZ_HIGH
            CMPA LINE_LO
            BLO  EZ_LOW
            CLRA
            RTS
EZ_HIGH     LDAA #1
            RTS
EZ_LOW      LDAA #2
            RTS

;*****************************************************************
;* EF_SIDE: Z = 1 if a HIGH E-F reading means "steer starboard"  *
;*****************************************************************
EF_SIDE     LDAA LINE_POL
            EORA #EF_SWAP
            RTS

;*****************************************************************
;* CHK_BUMPERS: latch a rear bumper tap (forward run only)       *
;*****************************************************************
CHK_BUMPERS LDAA NAV_MODE
            CMPA #MODE_EXPL
            BNE  CB_EXIT
            BRSET PORTAD0,#REAR_BUMP,CB_EXIT
            MOVB #1,REAR_FLAG
CB_EXIT     RTS

;*****************************************************************
;* ANY_BUMPER: A = pressed bumper bits, Z = 1 if none pressed    *
;*****************************************************************
ANY_BUMPER  LDAA PORTAD0
            COMA                  ; pressed = 1
            ANDA #BOTH_BUMP
            RTS

;*****************************************************************
;* Timer helpers (TOF_COUNTER counts at 23 Hz)                   *
;* TIMER_ELAPSED: A = ticks since TIMER_START (8-bit, wraps OK)  *
;*****************************************************************
TIMER_START MOVB TOF_COUNTER,T_START
            RTS

TIMER_ELAPSED LDAA TOF_COUNTER
            SUBA T_START
            RTS

;*****************************************************************
;* Wheel rotation counter helpers                                *
;* ENC_SUM:   D = starboard + port counts                        *
;* ENC_VALID: A = 1 (Z = 0) if the counters can be trusted:      *
;*            both wheels have counted at least ENC_MIN and they *
;*            did not count while the robot was standing still   *
;*****************************************************************
ENC_SUM     LDD  ENC_STAR
            ADDD ENC_PORT
            RTS

ENC_VALID   LDAA #USE_ENC         ; switched off?
            BEQ  EV_NO
            TST  ENC_NOISY
            BNE  EV_NO
            LDD  ENC_STAR
            CPD  #ENC_MIN
            BLO  EV_NO
            LDD  ENC_PORT
            CPD  #ENC_MIN
            BLO  EV_NO
            LDAA #1
            RTS
EV_NO       CLRA
            RTS

;*****************************************************************
;* Motor commands                                                *
;* Directions are set here in PORTA. The power of each motor     *
;* goes into DUTY_PORT / DUTY_STAR (0 = off .. 20 = full) and    *
;* the PWM interrupt switches PT4 / PT5.                         *
;*****************************************************************
M_STOP      CLR  DUTY_PORT        ; both off
            CLR  DUTY_STAR
            RTS

M_FWD       BCLR PORTA,#BOTH_DIR  ; both forward
            MOVB #FWD_DUTY,DUTY_PORT
            MOVB #FWD_DUTY,DUTY_STAR
            RTS

M_REV       BSET PORTA,#BOTH_DIR  ; both reverse
            MOVB #REV_DUTY,DUTY_PORT
            MOVB #REV_DUTY,DUTY_STAR
            RTS

M_VEER_L    BCLR PORTA,#BOTH_DIR  ; port wheel slower:
            MOVB #VEER_DUTY,DUTY_PORT ;  gentle curve to port
            MOVB #FWD_DUTY,DUTY_STAR
            RTS

M_VEER_R    BCLR PORTA,#BOTH_DIR  ; starboard wheel slower:
            MOVB #FWD_DUTY,DUTY_PORT ;  gentle curve to starboard
            MOVB #VEER_DUTY,DUTY_STAR
            RTS

M_HARD_L    BCLR PORTA,#BOTH_DIR  ; port wheel stopped:
            CLR  DUTY_PORT        ;  tight turn to port
            MOVB #FWD_DUTY,DUTY_STAR
            RTS

M_HARD_R    BCLR PORTA,#BOTH_DIR  ; starboard wheel stopped:
            MOVB #FWD_DUTY,DUTY_PORT ;  tight turn to starboard
            CLR  DUTY_STAR
            RTS

M_SPIN_L    BSET PORTA,#PORT_DIR  ; port reverse, starboard forward:
            BCLR PORTA,#STAR_DIR  ;  spin counter-clockwise
            MOVB #SPIN_DUTY,DUTY_PORT
            MOVB #SPIN_DUTY,DUTY_STAR
            RTS

M_SPIN_R    BCLR PORTA,#PORT_DIR  ; port forward, starboard reverse:
            BSET PORTA,#STAR_DIR  ;  spin clockwise
            MOVB #SPIN_DUTY,DUTY_PORT
            MOVB #SPIN_DUTY,DUTY_STAR
            RTS

;*****************************************************************
;* Guider routines (based on the eebot read-guider example)      *
;*****************************************************************

;*****************************************************************
;* READ_SENSORS                                                  *
;* Turns the guider LEDs on, reads the 5 sensors into            *
;* SENSOR_LINE..SENSOR_STBD and turns the LEDs off again. Each   *
;* sensor is selected, given SENSOR_DLY to settle, and converted *
;* 4 times on AN1; the 4 results are averaged. The order comes   *
;* from RD_ORDER, the multiplexer code from SEL_TABLE.           *
;* Passed: nothing.  Returns: SENSOR_LINE..SENSOR_STBD           *
;* Clobbers: A, B, X, Y                                          *
;*****************************************************************
READ_SENSORS BSET PORTA,#GUIDER_LED ; guider LEDs on
            CLR  SENSOR_NUM       ; loop count 0..4
RS_LOOP     LDX  #RD_ORDER        ; which sensor is next?
            LDAB SENSOR_NUM       ;       -"-
            LDAB B,X              ;       -"-
            STAB SENSOR_IDX       ;       -"-
            LDX  #SEL_TABLE       ; select it on the guider multiplexer
            LDAA B,X              ;       -"-
            JSR  SELECT_SENSOR    ;       -"-
            LDY  #SENSOR_DLY      ; let the LED and CdS cell settle
            JSR  del_50us         ;       -"-
            MOVB #$81,ATDCTL5     ; R-just., single channel AN1, start
            BRCLR ATDSTAT0,#$80,* ; wait for the sequence to complete
            CLRA                  ; D = sum of 4 conversions
            LDAB ATDDR0L          ;       -"-
            ADDB ATDDR1L          ;       -"-
            ADCA #0               ;       -"-
            ADDB ATDDR2L          ;       -"-
            ADCA #0               ;       -"-
            ADDB ATDDR3L          ;       -"-
            ADCA #0               ;       -"-
            LSRD                  ; divide by 4: average
            LSRD                  ;       -"-
            LDX  #SENSOR_LINE     ; store the reading
            LDAA SENSOR_IDX       ;       -"-
            STAB A,X              ;       -"-
            INC  SENSOR_NUM       ; next sensor
            LDAA SENSOR_NUM
            CMPA #5
            BLO  RS_LOOP
            BCLR PORTA,#GUIDER_LED ; guider LEDs off
            RTS

;*****************************************************************
;* SELECT_SENSOR (from the eebot read-guider example)            *
;* Puts the sensor number in A on PA4..PA2 without changing the  *
;* other PORTA bits (motor directions, LED enable).              *
;* Passed: sensor number in A.  Clobbers: A                      *
;*****************************************************************
SELECT_SENSOR PSHA                ; save the sensor number
            LDAA PORTA            ; clear the sensor selection bits
            ANDA #%11100011       ;       -"-
            STAA TEMP             ;  and save it in TEMP
            PULA                  ; get the sensor number
            ASLA                  ; shift it to bits 4..2
            ASLA                  ;       -"-
            ANDA #%00011100       ; clear the other bits
            ORAA TEMP             ; combine
            STAA PORTA            ; update the hardware
            RTS

;*****************************************************************
;* SENSE_PATTERN: threshold A, B, C, D into SENSOR_BITS          *
;*****************************************************************
SENSE_PATTERN CLRB
            MOVB THR_A,TEMP       ; A's own threshold
            LDAA SENSOR_BOW
            JSR  ON_LINE
            BEQ  SP_B
            ORAB #BIT_BOW
SP_B        MOVB THR_B,TEMP       ; B's own threshold
            LDAA SENSOR_PORT
            JSR  ON_LINE
            BEQ  SP_C
            ORAB #BIT_PORT
SP_C        MOVB THR_C,TEMP       ; C's own threshold
            LDAA SENSOR_MID
            JSR  ON_LINE
            BEQ  SP_D
            ORAB #BIT_MID
SP_D        MOVB THR_D,TEMP       ; D's own threshold
            LDAA SENSOR_STBD
            JSR  ON_LINE
            BEQ  SP_DONE
            ORAB #BIT_STBD
SP_DONE     STAB SENSOR_BITS
            RTS

;*****************************************************************
;* ON_LINE: is the reading in A over the line?                   *
;* Passed: A = reading, TEMP = that sensor's threshold           *
;* Dark line: reading >= TEMP.  Light line: reading < TEMP.      *
;* Returns: A = 1 (Z = 0) if yes, A = 0 (Z = 1) if no. Keeps B.  *
;*****************************************************************
ON_LINE     TST  LINE_POL
            BNE  OL_LIGHT
            CMPA TEMP
            BHS  OL_YES
            BRA  OL_NO
OL_LIGHT    CMPA TEMP
            BLO  OL_YES
OL_NO       CLRA
            RTS
OL_YES      LDAA #1
            RTS

;*****************************************************************
;* CALIBRATE (called in the START state)                         *
;* For A, B, C, D: threshold = (lowest + highest) / 2 of what    *
;* the sensor saw while learning. CAL_OK = 1 only if every one   *
;* of them saw at least MIN_CONTRAST of difference.              *
;* E-F centre = (lowest + highest) / 2 of the E-F readings while *
;* learning, so it does not matter exactly where the robot sits. *
;* E-F limits scale with the E-F range (highest - lowest), so a  *
;* robot with weak sensors still gets hard corrections:          *
;*   hard-correction error = 3/8 of the range (at least MIN_DB2) *
;*   dead band             = 3/32 of the range (at least MIN_DB) *
;*****************************************************************
CALIBRATE   MOVB #1,CAL_OK        ; OK unless a sensor fails
            LDX  #CAL_MIN+1       ; A's lowest (its highest is 5 on)
            LDY  #THR_A           ; A's threshold
            LDAB #4               ; A, B, C, D
CA_LOOP     PSHB                  ; save the count
            LDAA 5,X              ; difference = highest - lowest
            SUBA 0,X              ;       -"-
            BLO  CA_BAD           ;  (nothing seen yet)
            CMPA #MIN_CONTRAST    ; big enough?
            BHS  CA_OK
CA_BAD      CLR  CAL_OK           ;  no: not learned yet
CA_OK       CLRA                  ; threshold = (lowest + highest) / 2
            LDAB 0,X              ;       -"-
            ADDB 5,X              ;       -"-
            ADCA #0               ;       -"-
            LSRD                  ;       -"-
            STAB 1,Y+             ;       -"-
            INX                   ; next sensor
            PULB                  ;       -"-
            DBNE B,CA_LOOP        ;       -"-
            MOVB #DEF_POL,LINE_POL ; dark line on a light floor
            CLRA                  ; E-F centre = (lowest + highest) / 2
            LDAB CAL_MIN          ;  of the E-F readings (CAL_MIN and
            ADDB CAL_MAX          ;  CAL_MAX are the E-F ones)
            ADCA #0               ;       -"-
            LSRD                  ;       -"-
            STAB LINE_CTR         ;       -"-
            LDAB CAL_MAX          ; E-F range = highest - lowest
            SUBB CAL_MIN          ;       -"-
            BCC  CA_RANGE         ;  (nothing learned yet: 0)
            CLRB
CA_RANGE    LDAA #3               ; hard-correction error = 3/8 range
            MUL                   ;  D = 3 x range
            LSRD                  ;       -"-
            LSRD                  ;       -"-
            LSRD                  ;       -"-
            CMPB #MIN_DB2         ;  but at least MIN_DB2
            BHS  CA_DB2_OK
            LDAB #MIN_DB2
CA_DB2_OK   STAB EF_DB2
            LSRD                  ; dead band = 3/32 range
            LSRD                  ;       -"-
            CMPB #MIN_DB          ;  but at least MIN_DB
            BHS  CA_DB_OK
            LDAB #MIN_DB
CA_DB_OK    STAB EF_DB
            JSR  CAL_LIMITS
            RTS

;*****************************************************************
;* CAL_TRACK: keep the lowest and highest reading of each sensor *
;*****************************************************************
CAL_TRACK   LDX  #SENSOR_LINE     ; readings: LINE, A, B, C, D
            LDY  #CAL_MIN         ; their lowest (highest is 5 on)
            LDAB #5               ; 5 sensors
CT_LOOP     LDAA 1,X+             ; next reading
            CMPA 0,Y              ; new lowest?
            BHS  CT_MAX
            STAA 0,Y              ;  yes: keep it
CT_MAX      CMPA 5,Y              ; new highest?
            BLS  CT_NEXT
            STAA 5,Y              ;  yes: keep it
CT_NEXT     INY
            DBNE B,CT_LOOP
            RTS

;*****************************************************************
;* CAL_RESET: forget all learned readings                        *
;*****************************************************************
CAL_RESET   LDX  #CAL_MIN
            LDAB #5
CZ_LOOP     MOVB #$FF,0,X         ; lowest starts at the top
            MOVB #$00,5,X         ; highest starts at the bottom
            INX
            DBNE B,CZ_LOOP
            CLR  CAL_OK           ; not learned
            RTS

;*****************************************************************
;* CAL_DEFAULTS: use the default calibration values              *
;*****************************************************************
CAL_DEFAULTS MOVB #DEF_THRESH,THR_A
            MOVB #DEF_THRESH,THR_B
            MOVB #DEF_THRESH,THR_C
            MOVB #DEF_THRESH,THR_D
            MOVB #DEF_POL,LINE_POL
            MOVB #DEF_CENTER,LINE_CTR
            MOVB #LINE_DB,EF_DB
            MOVB #LINE_DB2,EF_DB2
            CLR  CAL_OK
            JSR  CAL_LIMITS
            RTS

;*****************************************************************
;* CAL_LIMITS: LINE_HI / LO = LINE_CTR +/- EF_DB                 *
;*             LINE_HI2 / LO2 = LINE_CTR +/- EF_DB2              *
;*****************************************************************
CAL_LIMITS  LDAA LINE_CTR
            ADDA EF_DB
            BCC  CL_HI_OK
            LDAA #$FF
CL_HI_OK    STAA LINE_HI
            LDAA LINE_CTR
            SUBA EF_DB
            BCC  CL_LO_OK
            CLRA
CL_LO_OK    STAA LINE_LO
            LDAA LINE_CTR         ; and the hard-correction limits
            ADDA EF_DB2
            BCC  CL_HI2_OK
            LDAA #$FF
CL_HI2_OK   STAA LINE_HI2
            LDAA LINE_CTR
            SUBA EF_DB2
            BCC  CL_LO2_OK
            CLRA
CL_LO2_OK   STAA LINE_LO2
            RTS

;*****************************************************************
;* Display routines                                              *
;*****************************************************************

;*****************************************************************
;* UPDT_DISPL                                                    *
;* Builds the two LCD rows in TOP_LINE / BOT_LINE and writes     *
;* them to the LCD (no clear, so no flicker).                    *
;* START/GO screen, row 2: AA BB CC DD LL c b                    *
;*   raw A, B, C, D, E-F readings (hex), c = calibration         *
;*   (D/L/?), b = bumper. Row 1 cols 12-13: wheel counts (hex).  *
;* Clobbers: A, B, X, Y                                          *
;*****************************************************************
UPDT_DISPL  LDAB CRNT_STATE       ; state name -> TOP_LINE+0..6
            LSLB                  ;  B = 8 x state
            LSLB                  ;       -"-
            LSLB                  ;       -"-
            LDX  #STATE_NAMES     ;       -"-
            ABX                   ;       -"-
            LDY  #TOP_LINE        ;       -"-
            LDAB #7               ;       -"-
UD_NAME     LDAA 1,X+             ;       -"-
            STAA 1,Y+             ;       -"-
            DBNE B,UD_NAME        ;       -"-
            LDAA CRNT_STATE       ; turning: show L or R
            CMPA #ST_TURN
            BNE  UD_BATT
            LDAA #'R'
            LDAB TURN_DIR
            CMPB #TURN_L
            BNE  UD_TDIR
            LDAA #'L'
UD_TDIR     STAA TOP_LINE+5

UD_BATT     JSR  BATT_TEXT        ; battery -> TOP_LINE+7..11

            LDAA CRNT_STATE       ; START or GO: calibration screen
            CMPA #ST_ARMED
            BHI  UD_RUN
            JSR  CAL_SCREEN
            BRA  UD_WRITE

UD_RUN      LDAA #' '             ; e = rotation counters in use
            PSHA
            JSR  ENC_VALID
            PULA
            BEQ  UD_ENC
            LDAA #'e'
UD_ENC      STAA TOP_LINE+12
            LDAA #'X'             ; mode
            LDAB NAV_MODE
            BEQ  UD_MODE
            LDAA #'R'
UD_MODE     STAA TOP_LINE+13
            LDX  #DIR_TABLE       ; heading
            LDAB HEADING
            ANDB #3
            LDAA B,X
            STAA TOP_LINE+14

            LDX  #HEX_TABLE       ; row 2: junction count
            LDAB JUNC_NUM
            ANDB #$0F
            LDAA B,X
            STAA BOT_LINE+0
            LDAA #':'
            STAA BOT_LINE+1
            LDX  #MAZE_DIR        ; learned headings, junctions 1..8
            LDY  #BOT_LINE+2
            CLRB
UD_MAZE     CMPB JUNC_KNOWN
            BHS  UD_DASH
            LDAA B,X
            ANDA #3
            PSHX
            LDX  #DIR_TABLE
            LDAA A,X
            PULX
            BRA  UD_PUT
UD_DASH     LDAA #'-'
UD_PUT      STAA 1,Y+
            INCB
            CMPB #8
            BLO  UD_MAZE
            LDAA #' '
            STAA BOT_LINE+10
            JSR  PATTERN_TEXT     ; sensors -> BOT_LINE+11..14

UD_WRITE    LDAA #' '             ; bumper
            BRSET PORTAD0,#FWD_BUMP,UD_B1
            LDAA #'F'
UD_B1       BRSET PORTAD0,#REAR_BUMP,UD_B2
            LDAA #'R'
UD_B2       STAA BOT_LINE+15
            LDAA #' '             ; alive: blinks about 3 times a second
            LDAB TOF_COUNTER
            BITB #%00000100
            BEQ  UD_ALIVE
            LDAA #'*'
UD_ALIVE    STAA TOP_LINE+15

            LDAA #$80             ; write row 1
            JSR  cmd2LCD
            LDX  #TOP_LINE
            JSR  putsLCD
            LDAA #$C0             ; write row 2
            JSR  cmd2LCD
            LDX  #BOT_LINE
            JSR  putsLCD
            RTS

;*****************************************************************
;* CAL_SCREEN: rows for the START / GO states                    *
;*****************************************************************
CAL_SCREEN  JSR  ENC_SUM          ; wheel counts (low byte, hex)
            TBA
            JSR  BIN2ASC
            STD  TOP_LINE+12
            LDAA #' '
            STAA TOP_LINE+14
            LDAA SENSOR_BOW       ; raw readings
            JSR  BIN2ASC
            STD  BOT_LINE+0
            LDAA SENSOR_PORT
            JSR  BIN2ASC
            STD  BOT_LINE+3
            LDAA SENSOR_MID
            JSR  BIN2ASC
            STD  BOT_LINE+6
            LDAA SENSOR_STBD
            JSR  BIN2ASC
            STD  BOT_LINE+9
            LDAA SENSOR_LINE
            JSR  BIN2ASC
            STD  BOT_LINE+12
            LDAA #' '
            STAA BOT_LINE+2
            STAA BOT_LINE+5
            STAA BOT_LINE+8
            STAA BOT_LINE+11
            LDAA #'-'             ; '-' = learning now
            TST  CAL_LEARN
            BNE  CS_CAL
            LDAA #'?'             ; '?' = learning failed: redo it
            TST  CAL_OK
            BEQ  CS_CAL
            LDAA #'d'             ; 'd' = learned, but not on the line
            TST  CAL_RDY          ;  right now (A/C on it, B/D off)
            BEQ  CS_CAL
            LDAA #'D'             ; 'D' = ready: tap the front bumper
            TST  LINE_POL
            BEQ  CS_CAL
            LDAA #'L'
CS_CAL      STAA BOT_LINE+14
            RTS

;*****************************************************************
;* PATTERN_TEXT: A B C D letters (or '.') -> BOT_LINE+11..14     *
;*****************************************************************
PATTERN_TEXT LDAB SENSOR_BITS
            LDAA #'.'
            BITB #BIT_BOW
            BEQ  PT_1
            LDAA #'A'
PT_1        STAA BOT_LINE+11
            LDAA #'.'
            BITB #BIT_PORT
            BEQ  PT_2
            LDAA #'B'
PT_2        STAA BOT_LINE+12
            LDAA #'.'
            BITB #BIT_MID
            BEQ  PT_3
            LDAA #'C'
PT_3        STAA BOT_LINE+13
            LDAA #'.'
            BITB #BIT_STBD
            BEQ  PT_4
            LDAA #'D'
PT_4        STAA BOT_LINE+14
            RTS

;*****************************************************************
;* BATT_TEXT: battery voltage -> TOP_LINE+7..11 (e.g. " 9.8V")   *
;*****************************************************************
BATT_TEXT   MOVB #$90,ATDCTL5     ; R-just., mult., ch=0, start
            BRCLR ATDSTAT0,#$80,* ; wait until the sequence is complete
            LDAA ATDDR0L          ; ch0 result - battery voltage
            JSR  calcVolt         ; D = 1000 x Vbatt
            JSR  int2BCD          ; D -> BCD digits
            JSR  BCD2ASC          ; BCD digits -> ASCII
            LDAA THOUSANDS        ; volts digit blanked (under 1 V)?
            CMPA #$20
            BNE  BT_SHOW
            MOVB #$30,THOUSANDS   ;  show it as '0'
BT_SHOW     MOVB TEN_THOUS,TOP_LINE+7
            MOVB THOUSANDS,TOP_LINE+8
            MOVB #'.',TOP_LINE+9
            MOVB HUNDREDS,TOP_LINE+10
            MOVB #'V',TOP_LINE+11
            RTS

;*****************************************************************
;* BIN2ASC (from the eebot read-guider example)                  *
;* Converts the 8-bit value in A to 2 hex ASCII characters in D  *
;* (A = high digit, B = low digit). Clobbers X.                  *
;*****************************************************************
BIN2ASC     PSHA                  ; save a copy of the input number
            TAB                   ; and copy it into B
            ANDB #%00001111       ; strip off the upper nibble
            CLRA                  ; D = 000n, n = low nibble
            ADDD #HEX_TABLE       ; set up for indexed load
            XGDX
            LDAA 0,X              ; get the low nibble character
            PULB                  ; retrieve the input number into B
            PSHA                  ; and push the low nibble character
            RORB                  ; move the upper nibble down
            RORB
            RORB
            RORB
            ANDB #%00001111       ; strip off the upper nibble
            CLRA                  ; D = 000n, n = high nibble
            ADDD #HEX_TABLE       ; set up for indexed load
            XGDX
            LDAA 0,X              ; get the high nibble character
            PULB                  ; retrieve the low nibble character
            RTS

;*****************************************************************
;* Initialization routines                                       *
;*****************************************************************

;*****************************************************************
;* INIT_VARS: variables, maze memory, default calibration        *
;*****************************************************************
INIT_VARS   CLR  TOF_COUNTER
            MOVB #ST_START,CRNT_STATE
            MOVB #MODE_EXPL,NAV_MODE
            MOVB #EAST,HEADING    ; the robot starts facing east
            CLR  JUNC_NUM
            CLR  JUNC_KNOWN
            CLR  BACKTRACK
            CLR  U_SPIN
            MOVB #TURN_R,UT_DIR
            CLR  BLANKING
            CLR  LOST_CNT
            CLR  REAR_FLAG
            CLR  DUTY_PORT        ; motors off
            CLR  DUTY_STAR
            CLR  PWM_CNT
            CLR  LAST_SIDE
            CLR  ENC_NOISY
            MOVW #0,ENC_STAR
            MOVW #0,ENC_PORT
            LDX  #MAZE_IN         ; maze memory: all unknown ($FF)
            LDAB #3*MAX_JUNC
            LDAA #$FF
IV_FILL     STAA 1,X+
            DBNE B,IV_FILL
            CLR  TOP_LINE+16      ; LCD buffer terminators
            CLR  BOT_LINE+16
            LDX  #TOP_LINE        ; LCD buffers: spaces
            LDAB #16
            LDAA #' '
IV_TOP      STAA 1,X+
            DBNE B,IV_TOP
            LDX  #BOT_LINE
            LDAB #16
IV_BOT      STAA 1,X+
            DBNE B,IV_BOT
            JSR  CAL_DEFAULTS     ; until START learns the real values
            JSR  CAL_RESET        ; nothing learned yet
            CLR  CAL_LEARN        ;  (tap the rear bumper to learn)
            CLR  CAL_RDY
            RTS

;*****************************************************************
;* INIT_TIMER                                                    *
;*   TCNT on, prescale 16 (1.5 MHz), overflow interrupt (23 Hz)  *
;*   Channel 2: output compare, used only as a 1 ms interrupt    *
;*              for the motor PWM (pin not affected)             *
;*   Channels 0, 1: input capture on rising edges = wheel counts *
;*****************************************************************
INIT_TIMER  MOVB #%10000000,TSCR1 ; enable TCNT
            MOVB #%10000100,TSCR2 ; overflow interrupt, prescale 16
            MOVB #%10000000,TFLG2 ; clear TOF
            BCLR TIOS,#%00000011  ; ch1, ch0: input capture
            BSET TIOS,#%00000100  ; ch2: output compare
            MOVB #%00000101,TCTL4 ; ch1, ch0: capture rising edges
            LDD  TCNT             ; first PWM tick in 1 ms
            ADDD #PWM_TICK
            STD  TC2
            MOVB #%00000111,TFLG1 ; clear old ch2..ch0 flags
            LDAA #%00000100       ; enable ch2 interrupt
            LDAB #USE_ENC         ;  and ch1, ch0 if the counters
            BEQ  IT_NO_ENC        ;  are used
            ORAA #%00000011
IT_NO_ENC   STAA TIE
            RTS

;*****************************************************************
;* initAD: initialize the A/D converter                          *
;*   ATDCTL2 = $C0: power up the ATD (ADPU), fast flag clear     *
;*   ATDCTL3 = $00: 8 conversions per sequence                   *
;*   ATDCTL4 = $85: 8-bit resolution, 2 A/D clocks sample time,  *
;*                  prescaler = 12                               *
;*   ATDDIEN: AN03, AN02 (stern/bow bumpers) as digital inputs   *
;* Changes: Y                                                    *
;*****************************************************************
initAD      MOVB #$C0,ATDCTL2     ; power up AD, select fast flag clear
            LDY  #1               ; wait 1 x 50 us for the ATD to power up
            JSR  del_50us         ;       -"-
            MOVB #$00,ATDCTL3     ; 8 conversions in a sequence
            MOVB #$85,ATDCTL4     ; res=8, conv-clks=2, prescal=12
            BSET ATDDIEN,#$0C     ; configure pins AN03,AN02 as digital inputs
            RTS

;*****************************************************************
;* Utility subroutines                                           *
;*****************************************************************

;*****************************************************************
;* calcVolt: battery voltage equation                            *
;*   1000 x Vbatt = 39 x N_AD + 600                              *
;* Passed: A = N_AD.  Returns: D = 1000 x Vbatt.                 *
;*****************************************************************
calcVolt    LDAB #39              ; B = 39
            MUL                   ; D = A x B = 39 x N_AD
            ADDD #600             ; D = 39 x N_AD + 600
            RTS

;*****************************************************************
;* int2BCD: Integer to BCD Conversion Routine                    *
;* SOURCE: b16todec.asm by P. Hiscocks.                          *
;* Passed: D = binary number.  Returns: TEN_THOUS..UNITS.        *
;* Changes: A, B, X                                              *
;*****************************************************************
int2BCD     XGDX                  ; Save the binary number into .X
            LDAA #0               ; Clear the BCD_BUFFER
            STAA TEN_THOUS
            STAA THOUSANDS
            STAA HUNDREDS
            STAA TENS
            STAA UNITS
            STAA BCD_SPARE
            STAA BCD_SPARE+1

            CPX  #0               ; Check for a zero input
            BEQ  CON_EXIT         ; and if so, exit

            XGDX                  ; Not zero, get the binary number back to .D as dividend
            LDX  #10              ; Setup 10 (Decimal!) as the divisor
            IDIV                  ; Divide: Quotient is now in .X, remainder in .D
            STAB UNITS            ; Store remainder
            CPX  #0               ; If quotient is zero,
            BEQ  CON_EXIT         ; then exit

            XGDX                  ; else swap first quotient back into .D
            LDX  #10              ; and setup for another divide by 10
            IDIV
            STAB TENS
            CPX  #0
            BEQ  CON_EXIT

            XGDX                  ; Swap quotient back into .D
            LDX  #10              ; and setup for another divide by 10
            IDIV
            STAB HUNDREDS
            CPX  #0
            BEQ  CON_EXIT

            XGDX                  ; Swap quotient back into .D
            LDX  #10              ; and setup for another divide by 10
            IDIV
            STAB THOUSANDS
            CPX  #0
            BEQ  CON_EXIT

            XGDX                  ; Swap quotient back into .D
            LDX  #10              ; and setup for another divide by 10
            IDIV
            STAB TEN_THOUS

CON_EXIT    RTS                   ; We're done the conversion

;*****************************************************************
;* BCD2ASC: BCD to ASCII Conversion Routine                      *
;* SOURCE: bcdtoasc.asm by P. Hiscocks.                          *
;* Leading zeros become spaces; the units digit is never blank.  *
;* Passed/Returns: TEN_THOUS..UNITS.  Changes: A                 *
;*****************************************************************
BCD2ASC     LDAA #0               ; Initialize the blanking flag
            STAA NO_BLANK

C_TTHOU     LDAA TEN_THOUS        ; Check the 'ten_thousands' digit
            ORAA NO_BLANK
            BNE  NOT_BLANK1

ISBLANK1    LDAA #$20             ; It's blank
            STAA TEN_THOUS        ; so store a space
            BRA  C_THOU           ; and check the 'thousands' digit

NOT_BLANK1  LDAA TEN_THOUS        ; Get the 'ten_thousands' digit
            ORAA #$30             ; Convert to ascii
            STAA TEN_THOUS
            LDAA #$1              ; Signal that we have seen a 'non-blank' digit
            STAA NO_BLANK

C_THOU      LDAA THOUSANDS        ; Check the thousands digit for blankness
            ORAA NO_BLANK         ; If it's blank and 'no-blank' is still zero
            BNE  NOT_BLANK2

ISBLANK2    LDAA #$20             ; Thousands digit is blank
            STAA THOUSANDS        ; so store a space
            BRA  C_HUNS           ; and check the hundreds digit

NOT_BLANK2  LDAA THOUSANDS        ; (similar to 'ten_thousands' case)
            ORAA #$30
            STAA THOUSANDS
            LDAA #$1
            STAA NO_BLANK

C_HUNS      LDAA HUNDREDS         ; Check the hundreds digit for blankness
            ORAA NO_BLANK         ; If it's blank and 'no-blank' is still zero
            BNE  NOT_BLANK3

ISBLANK3    LDAA #$20             ; Hundreds digit is blank
            STAA HUNDREDS         ; so store a space
            BRA  C_TENS           ; and check the tens digit

NOT_BLANK3  LDAA HUNDREDS         ; (similar to 'ten_thousands' case)
            ORAA #$30
            STAA HUNDREDS
            LDAA #$1
            STAA NO_BLANK

C_TENS      LDAA TENS             ; Check the tens digit for blankness
            ORAA NO_BLANK         ; If it's blank and 'no-blank' is still zero
            BNE  NOT_BLANK4

ISBLANK4    LDAA #$20             ; Tens digit is blank
            STAA TENS             ; so store a space
            BRA  C_UNITS          ; and check the units digit

NOT_BLANK4  LDAA TENS             ; (similar to 'ten_thousands' case)
            ORAA #$30
            STAA TENS

C_UNITS     LDAA UNITS            ; No blank check necessary, convert to ascii.
            ORAA #$30
            STAA UNITS

            RTS                   ; We're done

;*****************************************************************
;* LCD routines (4-bit interface)                                *
;*****************************************************************

;*****************************************************************
;* initLCD: 4-bit data width, 2-line display, display on,        *
;* cursor and blinking off, shift cursor right.                  *
;* Changes: A, Y                                                 *
;*****************************************************************
initLCD     BSET DDRB,#%11111111  ; configure pins PB7,...,PB0 for output
            BSET DDRJ,#%11000000  ; configure pins PJ7(E), PJ6(RS) for output
            LDY  #2000            ; wait 2000 x 50 us = 100 ms for LCD
            JSR  del_50us         ; to be ready after power-up
            LDAA #$33             ; reset sequence: 8-bit function set
            JSR  cmd2LCD          ;       -"-
            LDY  #100             ; wait 5 ms
            JSR  del_50us         ;       -"-
            LDAA #$32             ; 8-bit function set, then select 4-bit
            JSR  cmd2LCD          ;       -"-
            LDAA #$28             ; set 4-bit data, 2-line display
            JSR  cmd2LCD          ;       -"-
            LDAA #$28             ; repeat as a full 4-bit command
            JSR  cmd2LCD          ;       -"-
            LDAA #$0C             ; display on, cursor off, blinking off
            JSR  cmd2LCD          ;       -"-
            LDAA #$06             ; move cursor right after entering a character
            JSR  cmd2LCD          ;       -"-
            RTS

;*****************************************************************
;* clrLCD: clear display and home cursor                         *
;* Changes: A, Y                                                 *
;*****************************************************************
clrLCD      LDAA #$01             ; clear display and return to home position
            JSR  cmd2LCD          ;       -"-
            LDY  #40              ; wait 2 ms until "clear" command is complete
            JSR  del_50us         ;       -"-
            RTS

;*****************************************************************
;* del_50us: ([Y] x 50us)-delay subroutine. E-clk = 41.67 ns     *
;* Inner loop = 7 x (PSHA+PULA) + 2 NOP + DBNE = 40 E-clk        *
;*            = 1.667 us;  30 inner loops = 50 us                *
;* Passed: Y = number of 50 us periods (X and A are preserved)   *
;*****************************************************************
del_50us:   PSHX                  ; 2 E-clk
eloop:      LDX  #30              ; 2 E-clk -
iloop:      PSHA                  ; 2 E-clk  |
            PULA                  ; 3 E-clk  |
            PSHA                  ; 2 E-clk  |
            PULA                  ; 3 E-clk  |
            PSHA                  ; 2 E-clk  |
            PULA                  ; 3 E-clk  |
            PSHA                  ; 2 E-clk  |
            PULA                  ; 3 E-clk  |
            PSHA                  ; 2 E-clk  | 50 us
            PULA                  ; 3 E-clk  |
            PSHA                  ; 2 E-clk  |
            PULA                  ; 3 E-clk  |
            PSHA                  ; 2 E-clk  |
            PULA                  ; 3 E-clk  |
            NOP                   ; 1 E-clk  |
            NOP                   ; 1 E-clk  |
            DBNE X,iloop          ; 3 E-clk -
            DBNE Y,eloop          ; 3 E-clk
            PULX                  ; 3 E-clk
            RTS                   ; 5 E-clk

;*****************************************************************
;* cmd2LCD: sends the command in accumulator A to the LCD        *
;*****************************************************************
cmd2LCD:    BCLR LCD_CNTR,#LCD_RS ; select the LCD Instruction Register (IR)
            JSR  dataMov          ; send data to IR
            RTS

;*****************************************************************
;* putsLCD: outputs a NULL-terminated string pointed to by X     *
;*****************************************************************
putsLCD     LDAA 1,X+             ; get one character from the string
            BEQ  donePS           ; reach NULL character?
            JSR  putcLCD          ; no: write it to the LCD
            BRA  putsLCD          ; and go get the next one
donePS      RTS

;*****************************************************************
;* putcLCD: outputs the character in accumulator A to the LCD    *
;*****************************************************************
putcLCD     BSET LCD_CNTR,#LCD_RS ; select the LCD Data Register (DR)
            JSR  dataMov          ; send data to DR
            RTS

;*****************************************************************
;* dataMov: sends A to the LCD IR or DR (depending on RS) as two *
;* nibbles on PB7..PB4: upper nibble first, then lower nibble.   *
;*****************************************************************
dataMov     BSET LCD_CNTR,#LCD_E  ; pull the LCD E-signal high
            STAA LCD_DAT          ; send the upper 4 bits of data to LCD
            BCLR LCD_CNTR,#LCD_E  ; pull the LCD E-signal low to complete the write oper.

            LSLA                  ; match the lower 4 bits with the LCD data pins
            LSLA                  ;       -"-
            LSLA                  ;       -"-
            LSLA                  ;       -"-

            BSET LCD_CNTR,#LCD_E  ; pull the LCD E-signal high
            STAA LCD_DAT          ; send the lower 4 bits of data to LCD
            BCLR LCD_CNTR,#LCD_E  ; pull the LCD E-signal low to complete the write oper.

            LDY  #1               ; adding this delay will complete the internal
            JSR  del_50us         ; operation for most instructions
            RTS

;*****************************************************************
;* Interrupt service routines                                    *
;*****************************************************************

;*****************************************************************
;* TOF_ISR: timer overflow, every 43.7 ms (23 Hz)                *
;* Counts TOF_COUNTER and blinks the alive LED (PT6).            *
;*****************************************************************
TOF_ISR     INC  TOF_COUNTER      ; increment the overflow count
            LDAA TOF_COUNTER      ; alive LED: on/off every 8 counts
            BITA #%00001000
            BEQ  TOF_LED_OFF
            BSET PTT,#ALIVE_LED
            BRA  TOF_CLR
TOF_LED_OFF BCLR PTT,#ALIVE_LED
TOF_CLR     MOVB #%10000000,TFLG2 ; clear TOF (by writing a 1 to it)
            RTI

;*****************************************************************
;* PWM_ISR: channel 2 output compare, every 1 ms                 *
;* Software PWM with a period of PWM_STEPS ms (50 Hz): each      *
;* motor is on for the first DUTY_PORT / DUTY_STAR ms.           *
;*****************************************************************
PWM_ISR     LDD  TC2              ; next tick 1 ms later
            ADDD #PWM_TICK
            STD  TC2
            MOVB #%00000100,TFLG1 ; clear C2F
            LDAA PWM_CNT          ; step through the period
            INCA
            CMPA #PWM_STEPS
            BLO  PWM_STEP
            CLRA
PWM_STEP    STAA PWM_CNT
            LDAB PTT              ; start with both motors off
            ANDB #NOT_SPD
            CMPA DUTY_PORT        ; port motor still in its on-time?
            BHS  PWM_P_OFF
            ORAB #PORT_SPD        ;  yes: on
PWM_P_OFF   CMPA DUTY_STAR        ; starboard motor still in its on-time?
            BHS  PWM_S_OFF
            ORAB #STAR_SPD        ;  yes: on
PWM_S_OFF   STAB PTT              ; update the motors
            RTI

;*****************************************************************
;* ENC_STAR_ISR / ENC_PORT_ISR: rotation counter edges           *
;*****************************************************************
ENC_STAR_ISR MOVB #%00000001,TFLG1 ; clear C0F
            LDX  ENC_STAR         ; count it
            INX
            STX  ENC_STAR
            RTI

ENC_PORT_ISR MOVB #%00000010,TFLG1 ; clear C1F
            LDX  ENC_PORT         ; count it
            INX
            STX  ENC_PORT
            RTI

;*****************************************************************
;* Interrupt Vectors                                             *
;*****************************************************************
            ORG  $FFFE
            DC.W Entry            ; Reset Vector

            ORG  $FFDE
            DC.W TOF_ISR          ; Timer Overflow Interrupt Vector

            ORG  $FFEA
            DC.W PWM_ISR          ; Timer Channel 2 Vector

            ORG  $FFEC
            DC.W ENC_PORT_ISR     ; Timer Channel 1 Vector

            ORG  $FFEE
            DC.W ENC_STAR_ISR     ; Timer Channel 0 Vector