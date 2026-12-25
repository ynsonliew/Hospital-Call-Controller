/* ---------------------------------------------------------------
 * CMPE2003 Design Assignment - Hospital Call Controller
 * MSP-EXP430FR5739 Experimenter Board
 *
 * Group 3 Class 9
 *
 * Group Members:
 *	Alexander Yau 		22883296
 *	Karthik Avasarala 	22852937
 *	Ynson Liew			23151583
 *
 * Additional notes:
 * - Architecture (interrupt driven; main() only formats text then sleeps)
 ---------------------------------------------------------------*/

#include "msp430fr5739.h"

/* ----- Timing constants (in ms) ----- */
#define TICK_CCR0         (1000 - 1)   // 1 ms timer tick: SMCLK = 8MHz/8 = 1 MHz, up mode is 0...TA0CCR0 and period = CCR0 + 1 = 1000
#define NORMAL_STEP_MS    750          // between specified 500-1000 ms per LED1-4 in normal call
#define EMERG_TOGGLE_MS   150          // between specified 100-200 ms per LED5-8 in emergency call
#define SETTLE_MS         40           // debounce + "pressed together" period
#define RELEASE_MS        30           // button released after this period

/* --------- Hardware mapping --------- */
#define S1_BIT            BIT0         // Switch 1 - P4.0 (active low)
#define S2_BIT            BIT1         // Switch 2 - P4.1 (active low)
#define LED14_MASK        0x0F         // LED1-4 - PJ.0-PJ.3
#define LED58_MASK        0xF0         // LED5-8 - P3.4-P3.7

/* ------- UART event log sizes ------- */
#define TX_SIZE           256		   // bytes
#define TX_MASK           (TX_SIZE - 1)
#define EVT_SIZE          8			   // number of records (bytes)
#define EVT_MASK          (EVT_SIZE - 1)
#define REC_MAX           80           // longest formatted record (~70 characters with margin)

/* - Event codes & corresponding text - */
// event records: ready/idle (plus SYSTEM STOP), normal start/progress/complete, emergency start/complete, suspend/resume, S1 ignored
enum {
	EV_READY,
	EV_NORMAL_START,
	EV_NORMAL_PROGRESS,
	EV_NORMAL_COMPLETE,
	EV_EMERG_START,
	EV_EMERG_START_SUSPEND,
	EV_EMERG_COMPLETE,
	EV_EMERG_COMPLETE_RESUME,
	EV_S1_IGNORED,
	EV_S1_IGNORED_SIMULT,
	EV_SYSTEM_STOP
};

// evtText[] is the message for UART event log
static const char * const evtText[] = {
	"SYSTEM READY: IDLE",
	"S1 -> NORMAL CALL START",
	"NORMAL CALL PROGRESS",
	"S1 -> NORMAL CALL COMPLETE",
	"S2 -> EMERGENCY CALL START",
	"S2 -> EMERGENCY CALL START; NORMAL CALL SUSPEND",
	"S2 -> EMERGENCY CALL COMPLETE",
	"S2 -> EMERGENCY CALL COMPLETE; NORMAL CALL RESUME",
	"S1 IGNORED: EMERGENCY CALL ACTIVE",
	"S1 IGNORED: SIMULTANEOUS WITH S2",
	"SYSTEM STOP: IDLE; ENTERING LOW POWER MODE"
};

/* ---------- Task state and counter (the 'scheduler') ----------
 * NB: 'volatile' as changed in the ISR and compiler cannot cache them (i.e. cannot save it as temporary data to save space)
 * Based on 2 flags (State Variables):
 *   normalActive emergencyActive   meaning:
 *        0            0            IDLE
 *        1            0            NORMAL running
 *        1            1            NORMAL suspended, EMERGENCY running
 *        0            1            EMERGENCY running (no normal call)
*/
volatile unsigned long sysTicks        = 0;   // ms since start
volatile unsigned char normalActive    = 0;   // 1 = normal call exists (running OR suspended)
volatile unsigned char emergencyActive = 0;   // 1 = emergency call exists (takes precedence)
volatile unsigned char normalLed       = 0;   // 0-3 -> LED1-LED4 (frozen during emergency)
volatile unsigned int  normalRemaining = 0;   // ms left in current LED step (kept on suspend)
volatile unsigned int  emergCount      = 0;   // ms since last LED5-8 toggle

volatile unsigned char btnCount = 0;          // ms left in the press window (0 = no window open)
static unsigned char   btnHeld  = 0;          // buttons already handled, waiting for release
static unsigned char   relCount[2] = {0, 0};  // stable-release counters (S1, S2)

/* Event Queue:
 * Producer = timer ISR (or main() before interrupts begin) [logEvent]
 * Consumer = main() [processEvents]
 */
typedef struct {
	unsigned long ms;
	unsigned char code;
	unsigned char arg;                         // LED number 1-4, or 0 = none
} EventRec;

volatile EventRec     evtQueue[EVT_SIZE];
volatile unsigned char evtHead = 0;
volatile unsigned char evtTail = 0;
volatile unsigned char wakeMain = 0;           // set when an event was queued

/* UART TX ring buffer:
 * Producer = main() [txPutc]
 * Consumer = USCI_A0 ISR (1 byte per interrupt)
 */
volatile char          txRing[TX_SIZE];
volatile unsigned int  txHead = 0;
volatile unsigned int  txTail = 0;
volatile unsigned char txBusy = 0;             // 1 = TX interrupt chain is running

/* ---------- Function declarations ---------- */
// function grouping: init > event queue > task action > button logic > ISR > UART text outputs
// NB: 'static' so private to this file

void initGPIO(void);
void initUART(void);
void initTimer(void);

static void logEvent(unsigned char code, unsigned char arg);
static void showNormalLed(void);
static void normalStart(void);
static void normalEnd(void);
static void emergencyStart(void);
static void emergencyEnd(void);
static void handleButtons(unsigned char pressed);
static void buttonTick(void);
static void armButtons(void);

static unsigned int txFree(void);
static unsigned char workPending(void);
static void txPutc(char c);
static void txPuts(const char *s);
static void formatRecord(unsigned long ms, unsigned char code, unsigned char arg);
static void processEvents(void);
static void txKick(void);

/* =============================================================== */
/* Sets up hardware, wakes up when event queued, logs "SYSTEM READY" and any entry throug UART TX ring buffer,
   starts timer (from 0 ms), enables interrupts through loop, then sleeps in LMP0 */
void main(void)
{
	WDTCTL = WDTPW | WDTHOLD;           // stop watchdog

	initGPIO();							// does: LEDs outputs and are OFF, buttons are inputs -> Interrupts on falling edge (active low)
	initUART();							// does: initialise UART interface

	armButtons();                       // clear stale flags, enable S1/S2 interrupts
	logEvent(EV_READY, 0);              // "system ready/idle" record at 0 ms
	initTimer();                        // does: start the 1 ms system tick

	__enable_interrupt();

	for (;;)
	{
		processEvents();                // converts: queued events -> UART text -> TX ring buffer (then sleeps unless more work to do)

		__disable_interrupt();			// disable interrupts so event cannot arrive between check and sleep (STOPS MISSES)
		if (workPending())
			__enable_interrupt();                 // more to format: carry on
		else
			__bis_SR_register(LPM0_bits + GIE);   // LPM0 keeps SMCLK on for timer + UART. Turns CPU off unless work pending
		__no_operation();
	}
}

/* =============================================================== */
void initGPIO(void)
{
	// LEDs: are outputs, all off
	PJDIR |= LED14_MASK;
	P3DIR |= LED58_MASK;
	PJOUT &= ~LED14_MASK;
	P3OUT &= ~LED58_MASK;

	/* Buttons S1, S2: inputs with pull-ups, interrupt on falling edge (press) as active LOW.
	   The interrupt enable (P4IE) is controlled by armButtons(). */
	P4DIR &= ~(S1_BIT | S2_BIT);
	P4REN |=  (S1_BIT | S2_BIT);
	P4OUT |=  (S1_BIT | S2_BIT);
	P4IES |=  (S1_BIT | S2_BIT);

	/* Unused pins: input with pull-down so nothing floats (saves current).
	   Used pins are left alone: P2.0/P2.1 (UART), P3.4-P3.7 (LED5-8), PJ.0-PJ.3 (LED1-4),
	   P4.0/P4.1 (buttons), PJ.4/PJ.5 (crystal pins). */
	P1DIR  = 0x00;  P1REN  = 0xFF;  P1OUT  = 0x00;          // P1.0-P1.7 unused
	P2DIR &= ~0xFC; P2REN |= 0xFC;  P2OUT &= ~0xFC;         // P2.2-P2.7 unused
	P3DIR &= ~0x0F; P3REN |= 0x0F;  P3OUT &= ~0x0F;         // P3.0-P3.3 unused
}

/* USCI_A0 UART: 9600 baud, 8 data bits, no parity, 1 stop bit, SMCLK = 1 MHz.
   UCOS16 = 1, BRW = 6, BRF = 8, BRS = 0x20). */
void initUART(void)
{
	P2SEL1 |=  (BIT0 | BIT1);           // P2.0 = UCA0TXD, P2.1 = UCA0RXD
	P2SEL0 &= ~(BIT0 | BIT1);

	UCA0CTL1 = UCSSEL_2 | UCSWRST;      // SMCLK (more accurate than ACLK with error 0.6%), hold in reset while configuring
	UCA0BRW   = 6;
	UCA0MCTLW = 0x2081;
	UCA0CTL1 &= ~UCSWRST;               // release for operation
	UCA0IE    = 0;                      // TX interrupt is enabled only when there is an event log that can be sent
}

/* Timer_A0 CCR0 as the 1 ms system timer (up mode 0...999 then resets, CCR0 interrupt) */
void initTimer(void)
{
	TA0CCR0  = TICK_CCR0;
	TA0CCTL0 = CCIE;					// interrupts occur on each ms
	TA0CTL   = TASSEL_2 | MC_1 | TACLR; // SMCLK, up mode, clear timer
}

/* =============================================================== */
/* Event queue: store {timestamp, code, LED}. Runs during ISR and is SHORT in length*/
/* =============================================================== */
static void logEvent(unsigned char code, unsigned char arg)
{
	unsigned char next = (evtHead + 1) & EVT_MASK;

	if (next == evtTail)
		return;                         // is queue is full, drop

	evtQueue[evtHead].ms   = sysTicks;
	evtQueue[evtHead].code = code;
	evtQueue[evtHead].arg  = arg;
	evtHead  = next;
	wakeMain = 1;
}

/* =============================================================== */
/* Task actions and log corresponding event (called from the timer ISR via the button handler) */
/* =============================================================== */
static void showNormalLed(void)			// lights only the LED in LED1-4
{
	PJOUT = (PJOUT & ~LED14_MASK) | (1 << normalLed);
}

static void normalStart(void)			// start at LED1 with 750 ms step and log event
{
	normalLed       = 0;                // start at LED1
	normalRemaining = NORMAL_STEP_MS;
	normalActive    = 1;
	showNormalLed();
	logEvent(EV_NORMAL_START, 1);
}

static void normalEnd(void)				// turns LED1-4 when off
{
	normalActive = 0;
	PJOUT &= ~LED14_MASK;
	logEvent(EV_NORMAL_COMPLETE, 0);
}

static void emergencyStart(void)
{
	emergencyActive = 1;                // STOPS LED1-4 (normal call)
	emergCount      = 0;
	P3OUT |= LED58_MASK;                // flash begins with LED5-8s ON

	if (normalActive)					// log event with Normal SUSPENDED and current LED (1-4) recorded
		logEvent(EV_EMERG_START_SUSPEND, normalLed + 1);
	else								// if normal flag = 0, emergency START is logged
		logEvent(EV_EMERG_START, 0);
}

static void emergencyEnd(void)			
{
	emergencyActive = 0;                // normal resumes from normalLed / normalRemaining
	P3OUT &= ~LED58_MASK;				// turn OFF all LED5-8

	if (normalActive)					// log event resuming from current normal LED1-4
		logEvent(EV_EMERG_COMPLETE_RESUME, normalLed + 1);
	else
		logEvent(EV_EMERG_COMPLETE, 0);
}

/* ----- Button DECISION logic ----- 
 * This section is for the BUTTON LOGIC
 * - Called once per debounced press
 * - 'pressed' is the set of buttons that are down at the END of the press window (i.e. within the period SETTLE_MS of each other)
 * - S2 is checked FIRST
 *   > If together with S1, it is SIMULTANEOUS event (S1 ignored)
 *   > If S1 separately pressed, it is ignored and emergency continues
 * - Second S2 ends emergency, then S1 checked, and if nothing system is IDLE (LPM0)
 */
static void handleButtons(unsigned char pressed)
{
	unsigned char wasActive = (normalActive || emergencyActive);   // checks: is anything running before this press?

	if (pressed & S2_BIT)
	{
		if (emergencyActive)
			emergencyEnd();             // second S2 acknowledges
		else
			emergencyStart();           // normal call (if any) is suspended

		if (pressed & S1_BIT)           // S1 at the same time: dropped, but recorded as simultaneous
			logEvent(EV_S1_IGNORED_SIMULT, 0);
	}
	else if (pressed & S1_BIT)
	{
		if (emergencyActive)
			logEvent(EV_S1_IGNORED, 0); // must not touch the suspended normal call (i.e. emergency continues)
		else if (normalActive)
			normalEnd();                // second S1 acknowledges
		else
			normalStart();              // first S1 creates a normal call
	}

	/* A call just ended and nothing else is running: back to idle, CPU sleeps in LPM0 */
	if (wasActive && !normalActive && !emergencyActive)
		logEvent(EV_SYSTEM_STOP, 0);
}

/* ===============================================================
   Button DEBOUNCE (runs every 1 ms inside timer ISR)

   1. Port 4 ISR: after first falling edge of button S1 OR S2, switches edge
      interrupts off and starts a SETTLE_MS (40 ms) window.
   2. buttonTick(): at the end of the window, the buttons pressed at
      at that moment are read (stops multiple 'presses' from switch)
   3. handles button is held in btnHeld until it is released for
      RELEASE_MS (30 ms). This releases the bounce and other buttons
	  remain live.

   NB: armButtons(): clears stale edge flag and enables the interrupt
       for buttons that are NOT waiting for release (i.e. 'arming').
   NB: both buttons pressed within 40 ms are considered simultaneous.
   =============================================================== */
static void armButtons(void)
{
	P4IE  &= ~(S1_BIT | S2_BIT);
	P4IFG &= ~(S1_BIT | S2_BIT);                             // discard bounce edges
	P4IE  |= (unsigned char)((S1_BIT | S2_BIT) & ~btnHeld);  // INTERRUPT ENABLE
}

static void buttonTick(void)
{
	unsigned char i, bit, pressed;

	/* Release tracking for both buttons (i = 0, i = 1 are SEPArAATE CHECKS) that were already handled */
	if (btnHeld)
	{
		for (i = 0; i < 2; i++)
		{
			bit = (unsigned char)(1 << i);          // S1_BIT = 1, S2_BIT = 2

			if (!(btnHeld & bit))
				continue;                           // this button is not waiting for release
			if (!(P4IN & bit))
			{
				relCount[i] = 0;                    // still down or bouncing
				continue;
			}
			if (++relCount[i] >= RELEASE_MS)        // high (released) long enough
			{
				btnHeld &= (unsigned char)~bit;
				relCount[i] = 0;
				if (btnCount == 0)
					armButtons();                   // listen for this button again
			}
		}
	}

	/* Press window: runs only while btnCount (the 'window') is counting down */
	if (btnCount && --btnCount == 0)
	{
		pressed = (unsigned char)(~P4IN) & (S1_BIT | S2_BIT) & (unsigned char)~btnHeld;

		if (pressed)                                // 0 = just a glitch, ignore it
		{
			btnHeld |= pressed;
			handleButtons(pressed);
		}

		armButtons();                               // window closed: edge interrupts back on
	}
}

/* =============================================================== */
/* Timer_A0 CCR0 ISR - 1 ms tick                                   */
/* Scheduler priority: Emergency (11, 01) > Normal (10) > Idle (00)*/
/* =============================================================== */
#pragma vector = TIMER0_A0_VECTOR
__interrupt void timer_A0_ccr0_isr(void)
{
	sysTicks++;                         // (1) CCR0 flag is cleared automatically, ms ticks used for timestamps

	if (emergencyActive)                // (2) highest priority: normal counters are NOT touched, and current LED and remaining time frozen
	{                                   
		if (++emergCount >= EMERG_TOGGLE_MS)
		{
			emergCount = 0;
			P3OUT ^= LED58_MASK;        // flash LED5-LED8 together
		}
	}
	else if (normalActive)				// (3) count step down. At 0, next LED, reload the 750 ms and log the PROGRESS log
	{
		if (--normalRemaining == 0)
		{
			normalLed = (normalLed + 1) & 0x03;   // 0,1,2,3,0,... cycle
			normalRemaining = NORMAL_STEP_MS;
			showNormalLed();
			logEvent(EV_NORMAL_PROGRESS, normalLed + 1);
		}
	}
	/* (4) else IDLE: nothing to do, all task LEDs are off */

	buttonTick();                       // (5) after the tasks, so a new task (debounce, decision, etc.) starts counting next tick

	if (wakeMain)                       // (6) if an event is waiting, main() format
	{
		wakeMain = 0;
		__bic_SR_register_on_exit(LPM0_bits);
	}
}

/* =============================================================== 
   Port 4 ISR - first falling edge (button edge detector) for S1/2
   - Starts debounce window (disable button interrupts, clears flags, btnCount set)
   - buttonTick() decides after bounce finishes
   - Interrupts off until buttonTick() re-arms
   =============================================================== */
#pragma vector = PORT4_VECTOR
__interrupt void port4_isr(void)
{
	P4IE  &= ~(S1_BIT | S2_BIT);
	P4IFG &= ~(S1_BIT | S2_BIT);
	btnCount = SETTLE_MS;               // open the press window
}

/* =============================================================== */
/* UART event log (runs in main context, interrupts enabled)       */
/* =============================================================== */

// no. of free bytes in ring = (tail - head - 1) & mask.
static unsigned int txFree(void)
{
	return (unsigned int)((txTail - txHead - 1) & TX_MASK);
}

// True when an event is waiting AND the TX ring buffer has room for a whole record 
static unsigned char workPending(void)
{
	return (evtTail != evtHead) && (txFree() >= REC_MAX);
}

// append a character (like LED number)
static void txPutc(char c)
{
	txRing[txHead] = c;
	txHead = (txHead + 1) & TX_MASK;
}

// append a string (longer text)
static void txPuts(const char *s)
{
	while (*s)
		txPutc(*s++);
}

/* NB: formatRecord() -> builds:  [001235 ms] S1 -> NORMAL CALL START; LED=1\r\n
   Timestamp shows ms modulo 1,000,000 (rolls over every 1000 s).
   Digits come from repeated % 10 and / 10.
   Text from evtText[code] (text at beginning declaration) */
static void formatRecord(unsigned long ms, unsigned char code, unsigned char arg)
{
	char ts[6];
	unsigned char i;

	ms %= 1000000UL;
	for (i = 6; i > 0; i--)
	{
		ts[i - 1] = (char)('0' + (unsigned char)(ms % 10));
		ms /= 10;
	}

	txPutc('[');
	for (i = 0; i < 6; i++)
		txPutc(ts[i]);
	txPuts(" ms] ");

	txPuts(evtText[code]);
	if (arg)
	{
		txPuts("; LED=");
		txPutc((char)('0' + arg));
	}
	txPuts("\r\n");
}

// processEvents(): consumers event queue, to free latest clot and format log.
static void processEvents(void)
{
	unsigned long ms;
	unsigned char code, arg;

	while (workPending())
	{
		ms   = evtQueue[evtTail].ms;            // copy first, then free the slot
		code = evtQueue[evtTail].code;
		arg  = evtQueue[evtTail].arg;
		evtTail = (evtTail + 1) & EVT_MASK;

		formatRecord(ms, code, arg);
	}

	txKick();
}

/* txKick: 
   - start the UAART transmission-interrupt chain.
   - IF UART idle, first byte written straight to UCA0TXBUF (transmit buffer) then enable TX interrupt.
   - USCI ISR sends the rest and interrupts off during check so cannot stop suddently. */
static void txKick(void)
{
	__disable_interrupt();
	if (!txBusy && txHead != txTail)
	{
		txBusy = 1;
		UCA0TXBUF = txRing[txTail];             // first byte written directly
		txTail = (txTail + 1) & TX_MASK;
		UCA0IE |= UCTXIE;                       // ISR sends the rest
	}
	__enable_interrupt();
}

/* =============================================================== */
/* USCI_A0 ISR - If TX buffer empty, send next byte. If done, disable TX Interrupt, clear txBusy and wake main() to format */
/* =============================================================== */
#pragma vector = USCI_A0_VECTOR
__interrupt void usciA0_isr(void)
{
	switch (__even_in_range(UCA0IV, 8))
	{
		case 0: break;                          // no interrupt
		case 2: break;                          // RX (recieve is NOT used)
		case 4:                                 // UCTXIFG: TX buffer empty. Send byte then stop interrupt once done
			if (txHead != txTail)
			{
				UCA0TXBUF = txRing[txTail];
				txTail = (txTail + 1) & TX_MASK;
			}
			else
			{
				UCA0IE &= ~UCTXIE;              // nothing left: stop TX interrupts
				txBusy = 0;
				__bic_SR_register_on_exit(LPM0_bits);   // let main() format more events
			}
			break;
		default: break;
	}
}
