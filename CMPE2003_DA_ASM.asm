; CMPE2003 Design Assignment - Hospital Call Controller (MSP430 Assembly)
; MSP-EXP430FR5739 Experimenter Board
;
; Group 3 Class 9
;
; Group Members:
;       Alexander Yau 		22883296
;	Karthik Avasarala 	22852937
;	Ynson Liew		23151583
;
; Additional Notes:
; - Architecture (interrupt driven; main only formats text and sleeps)
; - Registers used:
;   R4 = STATE   bit0 = normal call exists (running or suspended/idle), bit1 = emergency
;   R5 = LEDPOS  NORMAL LED mask: 01h,02h,04h,08h = LED1..LED4
;   R6 = NCOUNT  ms left in the current normal LED step (stored while suspended) [of 750 ms remaining]
;   R7 = ECOUNT  ms since the last LED5-8 toggle [of 150 ms remaining]
;   R8 = BTNCNT  ms left in the press window (0 = idle)
;   R9 = HELD    handled buttons waiting for release (bit0 = S1, bit1 = S2)
;   R10-R15      scratch registers. main() uses them freely; every ISR-side routine saves
;                the ones it uses.
;-----------------------------------------------------------------------------

        .cdecls C,LIST,"msp430.h"       ; Include MSP430FR5739 device header

        .def    RESET                   ; Export RESET label so linker can find it

;-----------------------------------------------------------------------------
; Constants
;-----------------------------------------------------------------------------
TICK        .equ    1000-1              ; TA0CCR0: 1 ms tick (SMCLK = 1 MHz, up mode as 0...999)
NORMAL_STEP .equ    750                 ; ms per normal LED step (spec: 500-1000 ms)
EMERG_TOG   .equ    150                 ; ms per LED5-8 change   (spec: 100-200 ms)
SETTLE_MS   .equ    40                  ; debounce + "pressed together" window
RELEASE_MS  .equ    30                  ; button must be released for this long before next press considered

BTN_S1      .equ    BIT0                ; S1 = P4.0
BTN_S2      .equ    BIT1                ; S2 = P4.1
LED14       .equ    00Fh                ; PJ.0-PJ.3  (LED1-LED4)
LED58       .equ    0F0h                ; P3.4-P3.7  (LED5-LED8)

FLG_NORMAL  .equ    BIT0                ; STATE bit: normal call exists?
FLG_EMERG   .equ    BIT1                ; STATE bit: emergency call exists?

TX_MASK     .equ    0FFh                ; TX ring buffer = 256 bytes (index wraps with AND)
EVT_MASK    .equ    03Fh                ; event queue = 8 entries x 8 bytes = 64 bytes
REC_MAX     .equ    80                  ; longest formatted record (~70 characters with margin)

; Event codes (index into the evtText table)
EV_READY            .equ    0
EV_NORMAL_START     .equ    1
EV_NORMAL_PROGRESS  .equ    2
EV_NORMAL_COMPLETE  .equ    3
EV_EMERG_START      .equ    4
EV_EMERG_START_SUSP .equ    5
EV_EMERG_COMPLETE   .equ    6
EV_EMERG_COMP_RESUM .equ    7
EV_S1_IGNORED       .equ    8
EV_S1_IGNORED_SIM   .equ    9
EV_SYSTEM_STOP      .equ    10

; only ISR changes these registers
STATE       .set    R4                  ; task flags (normal or emergency)
LEDPOS      .set    R5                  ; current normal LED number
NCOUNT      .set    R6                  ; normal step time remaining (ms)
ECOUNT      .set    R7                  ; emergency flash counter time remaining (ms)
BTNCNT      .set    R8                  ; press-window countdown (ms)
HELD        .set    R9                  ; handled buttons waiting for release

;-----------------------------------------------------------------------------
; Variables held in RAM (RAM is NOT cleared at reset - RESET clears them)
;-----------------------------------------------------------------------------
        .bss    sysTicks, 4             ; 32-bit ms counter (low word first)
        .bss    relCount, 4             ; release counters: word 0 = S1, word 1 = S2
        .bss    evtQueue, 64            ; event queue: 8 entries of 4 words
                                        ;   [ms low, ms high, code, arg]
        .bss    evtHead, 2              ; byte offset of next free slot (producer = timer ISR)
        .bss    evtTail, 2              ; byte offset of oldest event   (consumer = main)
        .bss    wakeMain, 2             ; 1 = an event was queued (flag to wake MAIN from LMP0)
        .bss    txRing, 256             ; UART TX ring buffer
        .bss    txHead, 2               ; next free byte (producer = main)
        .bss    txTail, 2               ; next byte to send (consumer = USCI ISR)
        .bss    txBusy, 2               ; 1 = TX interrupt chain is running

;-----------------------------------------------------------------------------
; Code section
;-----------------------------------------------------------------------------

        .text

;-----------------------------------------------------------------------------
; Reset handler / program entry point
;-----------------------------------------------------------------------------

; Sets stack to the top of the RAM (0x2000) and grows down
; Does: stop watchdog timer, clear registers and variables, run InitGPIO/InitUART/ArmButton,
;       queue SYSTEM READY log with timestamp from 0 ms, starts the timer, EINT (enable interrupt)

RESET:
        MOV.W   #0x2000, SP             ; Stack at top of RAM (RAM = 1C00h-1FFFh)
        MOV.W   #WDTPW+WDTHOLD, &WDTCTL ; Stop Watchdog Timer

        CLR.W   STATE                   ; Idle: no calls
        MOV.B   #BIT0, LEDPOS           ; Normal LED starts at LED1
        CLR.W   NCOUNT
        CLR.W   ECOUNT
        CLR.W   BTNCNT
        CLR.W   HELD
        CLR.W   &sysTicks               ; Millisecond counter starts at 0
        CLR.W   &sysTicks+2
        CLR.W   &relCount
        CLR.W   &relCount+2
        CLR.W   &evtHead                ; Empty queues
        CLR.W   &evtTail
        CLR.W   &wakeMain
        CLR.W   &txHead
        CLR.W   &txTail
        CLR.W   &txBusy

        CALL    #InitGPIO               ; LEDs, buttons, unused pins
        CALL    #InitUART               ; 9600 8N1 on P2.0/P2.1
        CALL    #ArmButtons             ; Clear stale flags, enable S1/S2 interrupts

        MOV.W   #EV_READY, R12          ; "system ready / idle" record, timestamp 0
        CLR.W   R13
        CALL    #LogEvent

        CALL    #InitTimer              ; Start the 1 ms system tick
        NOP
        EINT                            ; Enable interrupts (main now runs with GIE = 1) then sleep
        NOP

;-----------------------------------------------------------------------------
; Main loop: format queued events in ProcessEvennts for UART text, then sleep until an ISR wakes up CPU
;-----------------------------------------------------------------------------
Mainloop:
        CALL    #ProcessEvents          ; queued events -> text -> TX ring buffer

        ; Sleep unless there is still work to do. Interrupts are disabled (DINT) while
        ; checking, so an event cannot slip in between the check and the sleep.
        DINT
        NOP                             ; required NOP after DINT
        CMP.W   &evtHead, &evtTail
        JEQ     Sleep                   ; no events waiting -> sleep
        CALL    #TxFree                 ; R12 = free bytes in TX ring
        CMP.W   #REC_MAX, R12
        JLO     Sleep                   ; events waiting but TX ring too full -> sleep
        NOP                             ; NOP before EINT (TI recommendation)
        EINT                            ; work to do: carry on
        NOP
        JMP     Mainloop

Sleep:
        BIS.W   #CPUOFF+GIE, SR         ; Enter LPM0 (CPUOFF) and enable interrupts together, SMCLK stays on for timer, UART
        NOP                             ; Required NOP after setting GIE
        JMP     Mainloop                ; An ISR woke up CPU: process events

;-----------------------------------------------------------------------------
; InitGPIO - LEDs, buttons, and unused pins
;-----------------------------------------------------------------------------
InitGPIO:
        BIS.B   #LED14, &PJDIR          ; PJ.0-PJ.3 outputs (LED1-4)
        BIS.B   #LED58, &P3DIR          ; P3.4-P3.7 outputs (LED5-8)
        BIC.B   #LED14, &PJOUT          ; All LEDs off
        BIC.B   #LED58, &P3OUT

        BIC.B   #BTN_S1+BTN_S2, &P4DIR  ; P4.0, P4.1 inputs
        BIS.B   #BTN_S1+BTN_S2, &P4OUT  ; Select PULL-UP (done before enabling resistor)
        BIS.B   #BTN_S1+BTN_S2, &P4REN  ; Enable pull-up resistors
        BIS.B   #BTN_S1+BTN_S2, &P4IES  ; Interrupt on high-to-low edge (press)

        ; Unused pins: inputs with pull-downs so nothing floats (saves current).
        ; Left alone: P2.0/P2.1 (UART), P3.4-P3.7 and PJ.0-PJ.3 (LEDs),
        ; P4.0/P4.1 (buttons), PJ.4/PJ.5 (crystal pins).
        CLR.B   &P1DIR                  ; P1.0-P1.7 unused: inputs
        CLR.B   &P1OUT                  ;   pull-DOWN selected ...
        MOV.B   #0FFh, &P1REN           ;   ... then enabled
        BIC.B   #0FCh, &P2DIR           ; P2.2-P2.7 unused
        BIC.B   #0FCh, &P2OUT
        BIS.B   #0FCh, &P2REN
        BIC.B   #00Fh, &P3DIR           ; P3.0-P3.3 unused
        BIC.B   #00Fh, &P3OUT
        BIS.B   #00Fh, &P3REN
        RET

;-----------------------------------------------------------------------------
; InitUART - eUSCI_A0: 9600 baud, 8 data bits, no parity, 1 stop bit
; SMCLK = 1 MHz: UCOS16 = 1, UCBR = 6, UCBRF = 8, UCBRS = 0x20 (same as Lab 4)
;-----------------------------------------------------------------------------
InitUART:
        BIS.B   #BIT0+BIT1, &P2SEL1     ; P2.0 = UCA0TXD, P2.1 = UCA0RXD  (SEL1:SEL0 = 1:0)
        BIC.B   #BIT0+BIT1, &P2SEL0
        MOV.W   #UCSSEL_2+UCSWRST, &UCA0CTLW0 ; SMCLK, 8N1, hold in reset while configuring
        MOV.W   #6, &UCA0BRW
        MOV.W   #02081h, &UCA0MCTLW     ; UCBRS = 20h, UCBRF = 8, UCOS16 = 1
        BIC.W   #UCSWRST, &UCA0CTLW0    ; Release for operation
        CLR.W   &UCA0IE                 ; TX interrupt is enabled only while sending
        RET

;-----------------------------------------------------------------------------
; InitTimer - Timer_A0 CCR0 as the 1 ms system timer
;-----------------------------------------------------------------------------
InitTimer:
        MOV.W   #TICK, &TA0CCR0         ; 1000 SMCLK counts = 1 ms
        MOV.W   #CCIE, &TA0CCTL0        ; Enable CCR0 interrupt
        MOV.W   #TASSEL_2+MC_1+TACLR, &TA0CTL ; SMCLK, up mode, clear timer
        RET

;-----------------------------------------------------------------------------
; ArmButtons - discard stale edges, then enable the interrupt of every button
;              that is NOT waiting for release.   (uses R14, saved)
;-----------------------------------------------------------------------------
ArmButtons:
        PUSH.W  R14
        BIC.B   #BTN_S1+BTN_S2, &P4IE   ; Interrupts off while we clear
        BIC.B   #BTN_S1+BTN_S2, &P4IFG  ; Discard bounce edges
        MOV.W   HELD, R14
        INV.B   R14                     ; 1 = button not held
        AND.B   #BTN_S1+BTN_S2, R14
        BIS.B   R14, &P4IE              ; Enable only the free buttons
        POP.W   R14
        RET

;-----------------------------------------------------------------------------
; Event queue
; LogEvent : R12 = event code, R13 = LED number 1-4 (or 0 = none).
;            Stores {timestamp, code, arg}. Destroys R12, R13; saves R14, R15.
;            Called from the timer ISR (or from RESET before interrupts start),
;            so it only copies a few words - formatting is done later by main.
; LedNum   : R13 = number 1-4 of the LED in LEDPOS.  Destroys R12.
;-----------------------------------------------------------------------------
LogEvent:
        PUSH.W  R14
        PUSH.W  R15
        MOV.W   &evtHead, R14           ; slot to fill (byte offset)
        MOV.W   R14, R15
        ADD.W   #8, R15
        AND.W   #EVT_MASK, R15          ; R15 = next head
        CMP.W   &evtTail, R15
        JEQ     LE_Done                 ; queue full: drop (cannot happen at human speeds)
        MOV.W   &sysTicks, evtQueue(R14)
        MOV.W   &sysTicks+2, evtQueue+2(R14)
        MOV.W   R12, evtQueue+4(R14)
        MOV.W   R13, evtQueue+6(R14)
        MOV.W   R15, &evtHead           ; publish the new entry
        MOV.W   #1, &wakeMain           ; tell the timer ISR to wake main
LE_Done:
        POP.W   R15
        POP.W   R14
        RET

LedNum:
        MOV.B   LEDPOS, R12
        MOV.W   #1, R13
LN_Loop:
        RRA.B   R12                     ; shift mask right, bit 0 -> carry
        JC      LN_Done                 ; carry = reached the lit bit
        INC.W   R13
        JMP     LN_Loop
LN_Done:
        RET

;-----------------------------------------------------------------------------
; Task actions (called from ButtonTick, i.e. inside the timer ISR)
;-----------------------------------------------------------------------------
ShowNormalLed:
        BIC.B   #LED14, &PJOUT          ; LED1-4 off
        BIS.B   LEDPOS, &PJOUT          ; current LED on
        RET

NormalStart:
        BIS.W   #FLG_NORMAL, STATE      ; First S1: start normal call at LED1
        MOV.B   #BIT0, LEDPOS
        MOV.W   #NORMAL_STEP, NCOUNT
        CALL    #ShowNormalLed
        MOV.W   #EV_NORMAL_START, R12   ; "S1 -> NORMAL CALL START; LED=1"
        MOV.W   #1, R13
        JMP     LogEvent                ; (tail call: its RET returns to our caller)

NormalEnd:
        BIC.W   #FLG_NORMAL, STATE      ; Second S1: acknowledge and end
        BIC.B   #LED14, &PJOUT          ; LED1-LED4 off
        MOV.W   #EV_NORMAL_COMPLETE, R12
        CLR.W   R13
        JMP     LogEvent

EmergencyStart:
        BIS.W   #FLG_EMERG, STATE       ; Scheduler now freezes the normal call
        CLR.W   ECOUNT
        BIS.B   #LED58, &P3OUT          ; Flash begins with LEDs on
        BIT.W   #FLG_NORMAL, STATE
        JZ      ES_NoNormal
        CALL    #LedNum                 ; normal call exists: it is suspended at LED n
        MOV.W   #EV_EMERG_START_SUSP, R12
        JMP     LogEvent
ES_NoNormal:
        MOV.W   #EV_EMERG_START, R12
        CLR.W   R13
        JMP     LogEvent

EmergencyEnd:
        BIC.W   #FLG_EMERG, STATE       ; Normal resumes from LEDPOS / NCOUNT
        BIC.B   #LED58, &P3OUT          ; LED5-LED8 off
        BIT.W   #FLG_NORMAL, STATE
        JZ      EE_NoNormal
        CALL    #LedNum                 ; normal call exists: it resumes at LED n
        MOV.W   #EV_EMERG_COMP_RESUM, R12
        JMP     LogEvent
EE_NoNormal:
        MOV.W   #EV_EMERG_COMPLETE, R12
        CLR.W   R13
        JMP     LogEvent

;-----------------------------------------------------------------------------
; HandleButtons - wrapper: runs the decision (HandleCore), then, if a call just
; ended and nothing else is running, logs "SYSTEM STOP: IDLE; ENTERING LOW POWER MODE".
; In: R12 = buttons pressed at the end of the window.
;-----------------------------------------------------------------------------
HandleButtons:
        PUSH.W  STATE                   ; remember the task state before this press
        CALL    #HandleCore
        POP.W   R12                     ; R12 = state before the press
        TST.W   R12
        JZ      HB_Out                  ; was idle: it cannot have just become idle
        TST.W   STATE
        JNZ     HB_Out                  ; a call is still running
        MOV.W   #EV_SYSTEM_STOP, R12    ; back to idle: CPU sleeps in LPM0
        CLR.W   R13
        JMP     LogEvent                ; (tail call: its RET returns to our caller)
HB_Out:
        RET

;-----------------------------------------------------------------------------
; HandleCore - a debounced decision.  R12 = buttons pressed at the end of
; the window (bit0 = S1, bit1 = S2).  S2 always wins.
;-----------------------------------------------------------------------------
HandleCore:
        BIT.B   #BTN_S2, R12
        JZ      S1Only                  ; S2 not pressed -> S1 only

        ; ---------------- S2 : emergency call ----------------
        PUSH.W  R12                     ; keep the pressed set across the calls
        BIT.W   #FLG_EMERG, STATE
        JNZ     S2End
        CALL    #EmergencyStart         ; first S2: start (normal, if any, suspended)
        JMP     S2Done
S2End:
        CALL    #EmergencyEnd           ; second S2: acknowledge
S2Done:
        POP.W   R12
        BIT.B   #BTN_S1, R12
        JZ      HB_Done                 ; S1 was not pressed with S2
        MOV.W   #EV_S1_IGNORED_SIM, R12 ; S1 at the same time: dropped, but recorded
        CLR.W   R13
        JMP     LogEvent
HB_Done:
        RET

        ; ---------------- S1 : normal call ----------------
S1Only:
        BIT.W   #FLG_EMERG, STATE
        JNZ     S1Ignored               ; S1 during an emergency: do nothing to the call
        BIT.W   #FLG_NORMAL, STATE
        JNZ     NormalEnd               ; second S1: acknowledge
        JMP     NormalStart             ; first S1: start

S1Ignored:
        MOV.W   #EV_S1_IGNORED, R12     ; suspended normal call is left untouched
        CLR.W   R13
        JMP     LogEvent

;-----------------------------------------------------------------------------
; ButtonTick - runs every 1 ms from the timer ISR (uses R12, R13, saved)
;-----------------------------------------------------------------------------
ButtonTick:
        PUSH.W  R12
        PUSH.W  R13

        ; ---- 1. Release tracking for buttons that were already handled ----
        TST.W   HELD
        JZ      WindowCheck             ; nothing waiting for release

        MOV.W   #relCount, R13          ; R13 -> counter of the current button
        MOV.B   #BTN_S1, R12            ; R12 = current button mask (S1 first)
RelLoop:
        BIT.B   R12, HELD
        JZ      RelNext                 ; this button is not held
        BIT.B   R12, &P4IN
        JZ      RelStill                ; pin low: still pressed or bouncing
        INC.W   0(R13)                  ; pin high: one more ms released
        CMP.W   #RELEASE_MS, 0(R13)
        JLO     RelNext                 ; not released long enough yet
        BIC.B   R12, HELD               ; released: stop tracking it
        CLR.W   0(R13)
        TST.W   BTNCNT
        JNZ     RelNext                 ; window open: it re-arms when the window ends
        CALL    #ArmButtons             ; listen for this button again
        JMP     RelNext
RelStill:
        CLR.W   0(R13)                  ; restart the stable-release count
RelNext:
        ADD.W   #2, R13                 ; next counter
        RLA.B   R12                     ; next button: S1 (01h) -> S2 (02h) -> end (04h)
        CMP.B   #004h, R12
        JNE     RelLoop

        ; ---- 2. Press window ----
WindowCheck:
        TST.W   BTNCNT
        JZ      BtnDone                 ; no window open
        DEC.W   BTNCNT
        JNZ     BtnDone                 ; window still open

        ; Window over: sample both buttons once
        MOV.B   &P4IN, R12
        INV.B   R12                     ; active low -> 1 = pressed
        AND.B   #BTN_S1+BTN_S2, R12
        MOV.W   HELD, R13
        INV.B   R13                     ; ignore buttons already handled
        AND.B   R13, R12                ; R12 = newly pressed buttons
        JZ      WinEnd                  ; none: it was just a glitch

        BIS.B   R12, HELD               ; these buttons must now be released
        CALL    #HandleButtons          ; R12 = pressed set
WinEnd:
        CALL    #ArmButtons             ; window closed: edge interrupts back on

BtnDone:
        POP.W   R13
        POP.W   R12
        RET

;-----------------------------------------------------------------------------
; Timer_A0 CCR0 ISR - 1 ms tick: scheduler first, then the button logic
; Priority: Emergency > Normal > Idle
; (CCR0 CCIFG is cleared automatically when this ISR is serviced)
;-----------------------------------------------------------------------------
TA0_ISR:
        ADD.W   #1, &sysTicks           ; 32-bit millisecond counter
        ADDC.W  #0, &sysTicks+2

        BIT.W   #FLG_EMERG, STATE       ; Emergency active? (highest priority)
        JZ      CheckNormal

        ; --- Emergency running: normal counters are NOT touched, so the
        ; --- normal LED and its remaining step time stay frozen.
        INC.W   ECOUNT
        CMP.W   #EMERG_TOG, ECOUNT
        JLO     TA0_Done                ; less than 150 ms since last toggle
        CLR.W   ECOUNT
        XOR.B   #LED58, &P3OUT          ; Flash LED5-LED8 together
        JMP     TA0_Done

CheckNormal:
        BIT.W   #FLG_NORMAL, STATE      ; Normal call active?
        JZ      TA0_Done                ; No -> idle, nothing to do

        DEC.W   NCOUNT                  ; One ms of this step used
        JNZ     TA0_Done                ; Step not finished yet

        MOV.W   #NORMAL_STEP, NCOUNT    ; Reload step time
        RLA.B   LEDPOS                  ; Move to next LED (01h->02h->04h->08h->10h)
        CMP.B   #010h, LEDPOS
        JNE     NextLed
        MOV.B   #BIT0, LEDPOS           ; Past LED4: wrap back to LED1
NextLed:
        CALL    #ShowNormalLed
        PUSH.W  R12                     ; log "NORMAL CALL PROGRESS; LED=n"
        PUSH.W  R13                     ; (save the registers main() may be using)
        CALL    #LedNum
        MOV.W   #EV_NORMAL_PROGRESS, R12
        CALL    #LogEvent
        POP.W   R13
        POP.W   R12

TA0_Done:
        CALL    #ButtonTick             ; debounce + button decisions (after the tasks,
                                        ; so a new task starts counting next tick)
        TST.W   &wakeMain
        JZ      TA0_Exit                ; no new event: stay asleep
        CLR.W   &wakeMain
        BIC.W   #CPUOFF, 0(SP)          ; wake main on RETI (saved SR is on top of the stack)
TA0_Exit:
        RETI

;-----------------------------------------------------------------------------
; Port 4 ISR - first falling edge of S1 or S2: only opens the press window.
; The decision is made later by ButtonTick. (P4IV is not used: it would report
; S1 first and break the rule "S2 wins when both are pressed".)
;-----------------------------------------------------------------------------
P4_ISR:
        BIC.B   #BTN_S1+BTN_S2, &P4IE   ; No more edge interrupts during the window
        BIC.B   #BTN_S1+BTN_S2, &P4IFG  ; Clear flags
        MOV.W   #SETTLE_MS, BTNCNT      ; Open the press window
        RETI

;-----------------------------------------------------------------------------
; UART TX ring buffer routines (main context)
;-----------------------------------------------------------------------------
; TxFree : R12 = free bytes in the ring = (tail - head - 1) & mask
TxFree:
        MOV.W   &txTail, R12
        SUB.W   &txHead, R12
        DEC.W   R12
        AND.W   #TX_MASK, R12
        RET

; TxPutc : R12 = character to append to the ring.  Preserves R13.
TxPutc:
        PUSH.W  R13
        MOV.W   &txHead, R13
        MOV.B   R12, txRing(R13)
        INC.W   R13
        AND.W   #TX_MASK, R13
        MOV.W   R13, &txHead
        POP.W   R13
        RET

; TxPuts : R13 = address of a zero-terminated string.  Uses R12; R13 ends past the zero.
TxPuts:
        MOV.B   @R13+, R12
        TST.B   R12
        JZ      TP_Done
        CALL    #TxPutc
        JMP     TxPuts
TP_Done:
        RET

; TxKick : start the TX interrupt chain if it is idle. Interrupts are off for the
;          check so the USCI ISR cannot finish "just now" and strand the new bytes.
TxKick:
        DINT
        NOP                             ; Required NOP after DINT
        TST.W   &txBusy
        JNZ     TK_Done                 ; already sending: the ISR will pick up the new bytes
        MOV.W   &txTail, R12
        CMP.W   &txHead, R12
        JEQ     TK_Done                 ; nothing to send
        MOV.W   #1, &txBusy
        MOV.B   txRing(R12), &UCA0TXBUF ; first byte written directly (UCTXIFG may be clear)
        INC.W   R12
        AND.W   #TX_MASK, R12
        MOV.W   R12, &txTail
        BIS.W   #UCTXIE, &UCA0IE        ; the ISR sends the rest
TK_Done:
        NOP                             ; NOP before EINT (TI recommendation)
        EINT
        NOP
        RET

;-----------------------------------------------------------------------------
; FormatRecord - turn one event into text in the TX ring buffer:
;      [001235 ms] S1 -> NORMAL CALL START; LED=1<CR><LF>
; In : R10:R11 = timestamp in ms (low:high), R14 = event code, R15 = LED (0 = none)
; The timestamp is shown modulo 1,000,000 ms (6 digits) by repeated subtraction
; of powers of ten - no divide instruction is needed.
;-----------------------------------------------------------------------------
FormatRecord:
        MOV.W   #PowTab, R13
ModLoop:                                ; ms = ms mod 1,000,000
        SUB.W   0(R13), R10
        SUBC.W  2(R13), R11
        JC      ModLoop                 ; no borrow: was >= 1,000,000, subtract again
        ADD.W   0(R13), R10             ; borrow: add the last subtraction back
        ADDC.W  2(R13), R11

        MOV.B   #05Bh, R12              ; '['
        CALL    #TxPutc
        ADD.W   #4, R13                 ; skip the 1,000,000 entry -> 100,000
DigLoop:
        CLR.W   R12                     ; R12 = digit = how many times it fits
DigSub:
        SUB.W   0(R13), R10
        SUBC.W  2(R13), R11
        JNC     DigUnder                ; borrow: it no longer fits
        INC.W   R12
        JMP     DigSub
DigUnder:
        ADD.W   0(R13), R10             ; add the last subtraction back
        ADDC.W  2(R13), R11
        ADD.B   #030h, R12              ; digit -> ASCII
        CALL    #TxPutc
        ADD.W   #4, R13                 ; next power of ten
        CMP.W   #PowTabEnd, R13
        JNE     DigLoop

        MOV.W   #StrMs, R13             ; " ms] "
        CALL    #TxPuts
        MOV.W   R14, R13                ; event text = evtText[code]
        RLA.W   R13                     ; word index -> byte offset
        MOV.W   evtText(R13), R13
        CALL    #TxPuts
        TST.W   R15
        JZ      FR_NoLed
        MOV.W   #StrLed, R13            ; "; LED="
        CALL    #TxPuts
        MOV.W   R15, R12
        ADD.B   #030h, R12              ; LED number -> ASCII
        CALL    #TxPutc
FR_NoLed:
        MOV.W   #StrCRLF, R13           ; end of line
        CALL    #TxPuts
        RET

;-----------------------------------------------------------------------------
; ProcessEvents - main context: move every queued event into the TX ring buffer
;-----------------------------------------------------------------------------
ProcessEvents:
PE_Loop:
        CMP.W   &evtHead, &evtTail
        JEQ     PE_Done                 ; queue empty
        CALL    #TxFree
        CMP.W   #REC_MAX, R12
        JLO     PE_Done                 ; not enough room for a whole record yet
        MOV.W   &evtTail, R13           ; copy the oldest entry first ...
        MOV.W   evtQueue(R13), R10      ;   timestamp low
        MOV.W   evtQueue+2(R13), R11    ;   timestamp high
        MOV.W   evtQueue+4(R13), R14    ;   event code
        MOV.W   evtQueue+6(R13), R15    ;   LED number
        ADD.W   #8, R13                 ; ... then free its slot
        AND.W   #EVT_MASK, R13
        MOV.W   R13, &evtTail
        CALL    #FormatRecord
        JMP     PE_Loop
PE_Done:
        CALL    #TxKick                 ; make sure the UART is sending
        RET

;-----------------------------------------------------------------------------
; USCI_A0 ISR - UART TX: send the next byte of the ring buffer
; Reading UCA0IV returns the pending source and clears its flag.
;-----------------------------------------------------------------------------
USCI_ISR:
        ADD.W   &UCA0IV, PC             ; jump table (each entry is one word)
        RETI                            ; 0: no interrupt
        RETI                            ; 2: UCRXIFG   (receiver not used)
        JMP     UCA_TX                  ; 4: UCTXIFG   (TX buffer empty)
        RETI                            ; 6: UCSTTIFG  (not used)
        RETI                            ; 8: UCTXCPTIFG (not used)

UCA_TX:
        PUSH.W  R12
        MOV.W   &txTail, R12
        CMP.W   &txHead, R12
        JEQ     TxEmpty                 ; ring empty: all sent
        MOV.B   txRing(R12), &UCA0TXBUF ; send next byte (this also clears UCTXIFG)
        INC.W   R12
        AND.W   #TX_MASK, R12
        MOV.W   R12, &txTail
        POP.W   R12
        RETI
TxEmpty:
        BIC.W   #UCTXIE, &UCA0IE        ; nothing left: stop TX interrupts
        CLR.W   &txBusy
        BIC.W   #CPUOFF, 2(SP)          ; wake main so it can format more events
        POP.W   R12                     ; (saved SR is at 2(SP) because R12 was pushed)
        RETI

;-----------------------------------------------------------------------------
; Constant data (stored in FRAM with the code)
;-----------------------------------------------------------------------------
        .align  2
PowTab:                                 ; powers of ten as 32-bit values (low word, high word)
        .word   04240h, 0000Fh          ; 1,000,000
        .word   086A0h, 00001h          ;   100,000
        .word   02710h, 00000h          ;    10,000
        .word   003E8h, 00000h          ;     1,000
        .word   00064h, 00000h          ;       100
        .word   0000Ah, 00000h          ;        10
        .word   00001h, 00000h          ;         1
PowTabEnd:

evtText:                                ; event code -> text
        .word   Txt0, Txt1, Txt2, Txt3, Txt4, Txt5, Txt6, Txt7, Txt8, Txt9, Txt10

Txt0:   .string "SYSTEM READY: IDLE"
        .byte   0
Txt1:   .string "S1 -> NORMAL CALL START"
        .byte   0
Txt2:   .string "NORMAL CALL PROGRESS"
        .byte   0
Txt3:   .string "S1 -> NORMAL CALL COMPLETE"
        .byte   0
Txt4:   .string "S2 -> EMERGENCY CALL START"
        .byte   0
Txt5:   .string "S2 -> EMERGENCY CALL START; NORMAL CALL SUSPEND"
        .byte   0
Txt6:   .string "S2 -> EMERGENCY CALL COMPLETE"
        .byte   0
Txt7:   .string "S2 -> EMERGENCY CALL COMPLETE; NORMAL CALL RESUME"
        .byte   0
Txt8:   .string "S1 IGNORED: EMERGENCY CALL ACTIVE"
        .byte   0
Txt9:   .string "S1 IGNORED: SIMULTANEOUS WITH S2"
        .byte   0
Txt10:  .string "SYSTEM STOP: IDLE; ENTERING LOW POWER MODE"
        .byte   0
StrMs:  .string " ms] "
        .byte   0
StrLed: .string "; LED="
        .byte   0
StrCRLF:
        .byte   0Dh, 0Ah, 0
        .align  2

;-----------------------------------------------------------------------------
; Interrupt vectors
;-----------------------------------------------------------------------------

        .sect   ".reset"                ; Reset vector
        .short  RESET

        .sect   TIMER0_A0_VECTOR        ; Timer_A0 CCR0 interrupt vector (0FFEAh)
        .short  TA0_ISR

        .sect   PORT4_VECTOR            ; Port 4 interrupt vector (0FFD0h)
        .short  P4_ISR

        .sect   USCI_A0_VECTOR          ; eUSCI_A0 interrupt vector (0FFF0h)
        .short  USCI_ISR

        .end
