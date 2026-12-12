/*----------------------------------------------------------------------------
 *      RL-ARM - RTX
 *----------------------------------------------------------------------------
 *      Name:    RTX_Config.c
 *      Purpose: Configuration of RTX Kernel for Philips LPC214x (ARM7)
 *      Project: Obstacle-Aware Motor & Safety System Using RTOS (Team 03)
 *----------------------------------------------------------------------------*/

#include <RTL.h>
#include <LPC214x.H>                     /* LPC214x definitions */

/*----------------------------------------------------------------------------
 *      RTX User configuration part BEGIN
 *----------------------------------------------------------------------------*/

//-------- <<< Use Configuration Wizard in Context Menu >>> -----------------
//
// <h>Task Definitions
// ===================
//
//   <o>Number of concurrent running tasks <0-250>
//   <i> Define max. number of tasks that will run at the same time.
//   <i> Default: 6 (Init_Task, Ultrasonic_Task, Motor_Task, Alert_Task, Logger_Task)
#ifndef OS_TASKCNT
 #define OS_TASKCNT     6
#endif

//   <o>Number of tasks with user-provided stack <0-250>
//   <i> Define the number of tasks that will use a bigger stack.
#ifndef OS_PRIVCNT
 #define OS_PRIVCNT     0
#endif

//   <o>Task stack size [bytes] <20-4096:8><#/4>
//   <i> Set the stack size for tasks which is assigned by the system.
//   <i> Default: 200
#ifndef OS_STKSIZE
 #define OS_STKSIZE     100
#endif

// <q>Check for the stack overflow
// ===============================
// <i> Include the stack checking code for a stack overflow.
#ifndef OS_STKCHECK
 #define OS_STKCHECK    1
#endif

//   <o>Number of user timers <0-250>
//   <i> Define max. number of user timers that will run at the same time.
#ifndef OS_TIMERCNT
 #define OS_TIMERCNT    0
#endif

//   <o>ISR FIFO Queue size<4=>   4 entries    <8=>   8 entries
//                         <12=> 12 entries   <16=> 16 entries
//                         <24=> 24 entries   <32=> 32 entries
//                         <48=> 48 entries   <64=> 64 entries
//                         <96=> 96 entries
//   <i> ISR functions store requests to this buffer when they are called
//   <i> from the IRQ handler.
#ifndef OS_FIFOSZ
 #define OS_FIFOSZ      16
#endif

// </h>
// <h>System Timer Configuration
// =============================
//   <o>RTX Kernel Timer <0=> Timer 0 <1=> Timer 1
//   <i> Define the ARM timer used as a system tick timer.
//   <i> Note: Timer 0 is used for HC-SR04 microsecond capture, so RTX uses Timer 1!
#ifndef OS_TIMER
 #define OS_TIMER       1
#endif

//   <o>Timer clock value [Hz] <1-1000000000>
//   <i> Set the timer clock value for selected timer.
//   <i> Default: 15000000 (15 MHz PCLK for 60 MHz CCLK with VPBDIV = 0)
#ifndef OS_CLOCK
 #define OS_CLOCK       15000000
#endif

//   <o>Timer tick value [us] <1-1000000>
//   <i> Set the timer tick interval for selected timer.
//   <i> Default: 1000 (1 ms RTOS system tick)
#ifndef OS_TICK
 #define OS_TICK        1000
#endif

// </h>
// <e>Round-Robin Task switching
// =============================
// <i> Enable Round-Robin Task switching for equal-priority tasks
// <i> (Motor_Task and Alert_Task both run at Priority 2).
#ifndef OS_ROBIN
 #define OS_ROBIN       1
#endif

//   <o>Round-Robin Timeout [ticks] <1-1000>
//   <i> Define how long a task will execute before a task switch.
//   <i> Default: 5
#ifndef OS_ROBINTOUT
 #define OS_ROBINTOUT   2
#endif

// </e>

//------------- <<< end of configuration section >>> -----------------------

// Standard library system mutexes
#ifndef OS_MUTEXCNT
 #define OS_MUTEXCNT    8
#endif

/*----------------------------------------------------------------------------
 *      RTX User configuration part END
 *----------------------------------------------------------------------------*/

#if   (OS_TIMER == 0)                                   /* Timer 0          */
 #define OS_TID_        4                               /*  Timer ID        */
 #define PCONP_         (1 << 1)                        /*  Power Control   */
 #define TIR_           T0IR                            /*  Interrupt Flag  */
 #define TIMR_          T0MR0                           /*  Match Register  */
 #define TTCR_          T0TCR                           /*  Timer Control   */
 #define TMCR_          T0MCR                           /*  Match Control   */
 #define TCNT_          T0TC                            /*  Counter         */
 #define TVAL_          (OS_TIM_ - 1)                   /*  Timer Value     */
#elif (OS_TIMER == 1)                                   /* Timer 1          */
 #define OS_TID_        5                               /*  Timer ID        */
 #define PCONP_         (1 << 2)                        /*  Power Control   */
 #define TIR_           T1IR                            /*  Interrupt Flag  */
 #define TIMR_          T1MR0                           /*  Match Register  */
 #define TTCR_          T1TCR                           /*  Timer Control   */
 #define TMCR_          T1MCR                           /*  Match Control   */
 #define TCNT_          T1TC                            /*  Counter         */
 #define TVAL_          (OS_TIM_ - 1)                   /*  Timer Value     */
#else
 #error OS_TIMER invalid
#endif

#define OS_TIM_         (OS_CLOCK * (OS_TICK / 1000000.0))
#define OS_TRV          ((U32)OS_TIM_ - 1)
#define OS_TVAL         (OS_TIM_ - (TCNT_ - TIMR_))
#define OS_TOVF         ((TIR_ >> 0) & 1)
#define OS_TFIRQ()      VICSoftInt = (1 << OS_TID_);
#define OS_TIACK()      TIR_ = 1; VICSoftIntClr = (1 << OS_TID_); VICVectAddr = 0;
#define OS_TINIT()      PCONP |= PCONP_;                         TIMR_ = OS_TRV;                         TMCR_ = 3;                         TTCR_ = 1;                         VICVectAddr15 = (U32)os_clock_interrupt;                         VICVectCntl15 = 0x20 | OS_TID_;                         VICIntEnable  = (1 << OS_TID_);

#define OS_LOCK()       VICIntEnClr   = (1 << OS_TID_);
#define OS_UNLOCK()     VICIntEnable  = (1 << OS_TID_);

/* WARNING: Using IDLE mode might cause you troubles while debugging. */
#define _idle_()        /* PCON |= 1; */

/*----------------------------------------------------------------------------
 *      Global Functions
 *----------------------------------------------------------------------------*/

extern void os_tick_hook(void);

/*--------------------------- os_idle_demon ---------------------------------*/

__task void os_idle_demon (void) {
  /* The idle demon is a system task, running when no other task is ready */
  for (;;) {
    _idle_();
  }
}

/*--------------------------- os_tmr_call -----------------------------------*/

void os_tmr_call (U16 info) {
  /* This function is called when the user timer has expired. */
  ;
}

/*--------------------------- os_error --------------------------------------*/

void os_error (U32 err_code) {
  /* This function is called when a runtime error is detected. */
  /* err_code: 1 = OS_ERR_STK_OVF, 2 = OS_ERR_FIFO_OVF, 4 = OS_ERR_MBX_OVF */
  for (;;);
}

/*----------------------------------------------------------------------------
 *      RTX Configuration Functions
 *----------------------------------------------------------------------------*/

#include <RTX_lib.c>

/*----------------------------------------------------------------------------
 * end of file
 *----------------------------------------------------------------------------*/
