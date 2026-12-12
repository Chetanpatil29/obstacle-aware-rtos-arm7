;/*****************************************************************************/
;/* STARTUP.S: Startup file for Philips LPC214x (ARM7TDMI-S)                  */
;/* Configured for Keil RTX RTOS (SWI_Handler imported from RTX library)      */
;/* Project: Obstacle-Aware Motor & Safety System Using RTOS (Team 03)        */
;/*****************************************************************************/

; Standard definitions of Mode bits and Interrupt (I & F) flags in PSRs
Mode_USR        EQU     0x10
Mode_FIQ        EQU     0x11
Mode_IRQ        EQU     0x12
Mode_SVC        EQU     0x13
Mode_ABT        EQU     0x17
Mode_UND        EQU     0x1B
Mode_SYS        EQU     0x1F

I_Bit           EQU     0x80            ; when I bit is set, IRQ is disabled
F_Bit           EQU     0x40            ; when F bit is set, FIQ is disabled

; Stack Configuration (User/System stack managed by RTX per task)
UND_Stack_Size  EQU     0x00000000
SVC_Stack_Size  EQU     0x00000040
ABT_Stack_Size  EQU     0x00000000
FIQ_Stack_Size  EQU     0x00000000
IRQ_Stack_Size  EQU     0x00000080
USR_Stack_Size  EQU     0x00000200

ISR_Stack_Size  EQU     (UND_Stack_Size + SVC_Stack_Size + ABT_Stack_Size + \
                         FIQ_Stack_Size + IRQ_Stack_Size)

                AREA    STACK, NOINIT, READWRITE, ALIGN=3
Stack_Mem       SPACE   USR_Stack_Size
__initial_sp    SPACE   ISR_Stack_Size
Stack_Top

; Heap Configuration (Zero heap: no dynamic memory allocation used)
Heap_Size       EQU     0x00000000

                AREA    HEAP, NOINIT, READWRITE, ALIGN=3
__heap_base
Heap_Mem        SPACE   Heap_Size
__heap_limit

; VPBDIV Setup: PCLK = 1/4 CCLK (15 MHz PCLK when CCLK = 60 MHz)
VPBDIV_SETUP    EQU     1
VPBDIV_Val      EQU     0x00000000

; Phase Locked Loop (PLL0) Setup: 12 MHz Crystal -> 60 MHz CCLK (M=5, P=2)
PLL_SETUP       EQU     1
PLLCFG_Val      EQU     0x00000024

; Memory Accelerator Module (MAM) Setup
MAM_SETUP       EQU     1
MAMCR_Val       EQU     0x00000002
MAMTIM_Val      EQU     0x00000004

; External Memory / Pin definitions
MEMMAP          EQU     0xE01FC040
PLLCON          EQU     0xE01FC080
PLLCFG          EQU     0xE01FC084
PLLSTAT         EQU     0xE01FC088
PLLFEED         EQU     0xE01FC08C
VPBDIV          EQU     0xE01FC100
MAMCR           EQU     0xE01FC000
MAMTIM          EQU     0xE01FC004

                PRESERVE8
                AREA    RESET, CODE, READONLY
                ARM

; Exception Vectors (Mapped to Flash at 0x00000000)
                IMPORT  SWI_Handler     ; RTX Kernel System Call Handler

Vectors         LDR     PC, Reset_Addr
                LDR     PC, Undef_Addr
                LDR     PC, SWI_Addr
                LDR     PC, PAbt_Addr
                LDR     PC, DAbt_Addr
                NOP                     ; Reserved Vector (ISP Checksum)
                LDR     PC, [PC, #-0x0FF0] ; Vector from VicVectAddr
                LDR     PC, FIQ_Addr

Reset_Addr      DCD     Reset_Handler
Undef_Addr      DCD     Undef_Handler
SWI_Addr        DCD     SWI_Handler
PAbt_Addr       DCD     PAbt_Handler
DAbt_Addr       DCD     DAbt_Handler
                DCD     0
IRQ_Addr        DCD     IRQ_Handler
FIQ_Addr        DCD     FIQ_Handler

Undef_Handler   B       Undef_Handler
PAbt_Handler    B       PAbt_Handler
DAbt_Handler    B       DAbt_Handler
IRQ_Handler     B       IRQ_Handler
FIQ_Handler     B       FIQ_Handler

; Reset Handler
                EXPORT  Reset_Handler
Reset_Handler

; Setup PLL0 (12 MHz -> 60 MHz CCLK)
                IF      PLL_SETUP != 0
                LDR     R0, =PLLCON
                MOV     R1, #0xAA
                MOV     R2, #0x55

                MOV     R3, #0x01
                STR     R3, [R0]
                STR     R1, [R0, #0x0C]
                STR     R2, [R0, #0x0C]

                LDR     R3, =PLLCFG_Val
                STR     R3, [R0, #0x04]
                STR     R1, [R0, #0x0C]
                STR     R2, [R0, #0x0C]

PLL_Loop        LDR     R3, [R0, #0x08]
                ANDS    R3, R3, #(1 << 10)
                BEQ     PLL_Loop

                MOV     R3, #0x03
                STR     R3, [R0]
                STR     R1, [R0, #0x0C]
                STR     R2, [R0, #0x0C]
                ENDIF

; Setup MAM
                IF      MAM_SETUP != 0
                LDR     R0, =MAMCR
                MOV     R1, #0x00
                STR     R1, [R0]
                LDR     R1, =MAMTIM_Val
                STR     R1, [R0, #0x04]
                LDR     R1, =MAMCR_Val
                STR     R1, [R0]
                ENDIF

; Setup VPBDIV (PCLK = 15 MHz)
                IF      VPBDIV_SETUP != 0
                LDR     R0, =VPBDIV
                LDR     R1, =VPBDIV_Val
                STR     R1, [R0]
                ENDIF

; Setup Stack for each mode
                LDR     R0, =Stack_Top

                MSR     CPSR_c, #Mode_UND:OR:I_Bit:OR:F_Bit
                MOV     SP, R0
                SUB     R0, R0, #UND_Stack_Size

                MSR     CPSR_c, #Mode_ABT:OR:I_Bit:OR:F_Bit
                MOV     SP, R0
                SUB     R0, R0, #ABT_Stack_Size

                MSR     CPSR_c, #Mode_FIQ:OR:I_Bit:OR:F_Bit
                MOV     SP, R0
                SUB     R0, R0, #FIQ_Stack_Size

                MSR     CPSR_c, #Mode_IRQ:OR:I_Bit:OR:F_Bit
                MOV     SP, R0
                SUB     R0, R0, #IRQ_Stack_Size

                MSR     CPSR_c, #Mode_SVC:OR:I_Bit:OR:F_Bit
                MOV     SP, R0
                SUB     R0, R0, #SVC_Stack_Size

; Enter User/System Mode and set User Stack
                MSR     CPSR_c, #Mode_SYS
                MOV     SP, R0

; Enter C Main Function
                IMPORT  __main
                LDR     R0, =__main
                BX      R0

; User Initial Stack & Heap
                IF      :DEF:__MICROLIB
                EXPORT  __initial_sp
                EXPORT  __heap_base
                EXPORT  __heap_limit
                ELSE
                IMPORT  __use_two_region_memory
                EXPORT  __user_initial_stackheap
__user_initial_stackheap
                LDR     R0, =  Heap_Mem
                LDR     R1, =(Stack_Mem + USR_Stack_Size)
                LDR     R2, = (Heap_Mem + Heap_Size)
                LDR     R3, = Stack_Mem
                BX      LR
                ENDIF

                END
