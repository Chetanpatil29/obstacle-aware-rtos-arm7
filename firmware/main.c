#include <LPC214x.h>
#include <RTL.h>
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * PIN DEFINITIONS (ARM7 - LPC2148)
 * Adjust Port 0 / Port 1 pin numbers if your physical trainer board uses
 * different header pins.
 * ============================================================================ */
#define TRIG_PIN        (1UL << 10)   // P0.10 - Ultrasonic Trigger (Output)
#define ECHO_PIN        (1UL << 11)   // P0.11 - Ultrasonic Echo (Input)

#define LED_PIN         (1UL << 16)   // P1.16 - Warning LED (Active High)
#define BUZZER_PIN      (1UL << 17)   // P1.17 - Warning Buzzer (Active High)
#define MOTOR_PIN       (1UL << 18)   // P1.18 - DC Motor IN1 (Active Low)

/* ============================================================================
 * SYSTEM CONSTANTS & THRESHOLDS
 * ============================================================================ */
#define SAFE_DISTANCE_CM    20.0f     // Obstacle threshold: 20 cm
#define LOG_BUFFER_SIZE     20        // Static circular buffer size
#define ULTRASONIC_TICKS    5         // Sampling interval: 5 RTOS ticks
#define LOGGER_TICKS        20        // Logging interval: 20 RTOS ticks
#define ECHO_TIMEOUT_US     30000     // ~5m max range timeout (30 ms)

/* ============================================================================
 * DATA STRUCTURES & SHARED STATE
 * ============================================================================ */
typedef struct {
    uint32_t timestamp_ticks;
    float    distance_cm;
    bool     obstacle_detected;
    bool     motor_running;
} LogEntry_t;

/* Shared System Variables */
volatile uint32_t sys_tick_count   = 0;
volatile float    current_distance = 100.0f;
volatile bool     OBSTACLE_FLAG    = false;
volatile bool     motor_active     = false;

/* Static Circular Logging Buffer (No dynamic memory allocation) */
LogEntry_t log_buffer[LOG_BUFFER_SIZE];
uint8_t    log_head  = 0;
uint8_t    log_count = 0;

/* RTOS Task IDs & Synchronization Mutex */
OS_TID tsk_ultrasonic;
OS_TID tsk_motor;
OS_TID tsk_alert;
OS_TID tsk_logger;
OS_MUT data_mutex;

/* ============================================================================
 * HARDWARE INITIALIZATION (ARM7 LPC2148)
 * ============================================================================ */
void Hardware_Init(void) {
    /* 1. Configure Pin Function Select (GPIO mode = 00) */
    PINSEL0 &= ~((3UL << 20) | (3UL << 22)); // P0.10, P0.11 as GPIO
    PINSEL2 &= ~(1UL << 3);                  // P1.16 - P1.31 as GPIO

    /* 2. Configure GPIO Directions */
    IODIR0 |= TRIG_PIN;                      // TRIG as Output
    IODIR0 &= ~ECHO_PIN;                     // ECHO as Input
    IOCLR0  = TRIG_PIN;                      // TRIG LOW initially

    IODIR1 |= (LED_PIN | BUZZER_PIN | MOTOR_PIN);
    IOCLR1  = (LED_PIN | BUZZER_PIN);        // LED & Buzzer OFF initially
    IOSET1  = MOTOR_PIN;                     // Motor OFF initially (Active-Low)

    /* 3. Configure Timer0 for 1 us resolution
     * Assuming PCLK = 15 MHz (default 60 MHz CCLK / 4 on LPC2148):
     * Prescaler = 14 -> Timer increments every (14 + 1) / 15 MHz = 1 us */
    T0TCR = 0x02;                            // Reset Timer0
    T0PR  = 14;                              // 1 us resolution at 15 MHz PCLK
    T0TCR = 0x00;                            // Stop Timer0 until needed
}

/* Microsecond delay using Timer0 */
void Delay_us(uint32_t us) {
    T0TCR = 0x02;                            // Reset Timer0
    T0TCR = 0x01;                            // Start Timer0
    while (T0TC < us);
    T0TCR = 0x00;                            // Stop Timer0
}

/* Measure HC-SR04 Distance in cm */
float Measure_Distance_CM(void) {
    uint32_t pulse_width_us = 0;
    uint32_t timeout = 0;

    /* Send >= 10 us Trigger Pulse */
    IOSET0 = TRIG_PIN;
    Delay_us(12);
    IOCLR0 = TRIG_PIN;

    /* Wait for ECHO to go HIGH */
    while (!(IOPIN0 & ECHO_PIN)) {
        if (++timeout > ECHO_TIMEOUT_US) return 400.0f;
    }

    /* Measure ECHO HIGH duration using Timer0 */
    T0TCR = 0x02;                            // Reset Timer0
    T0TCR = 0x01;                            // Start Timer0

    while (IOPIN0 & ECHO_PIN) {
        if (T0TC > ECHO_TIMEOUT_US) break;
    }

    T0TCR = 0x00;                            // Stop Timer0
    pulse_width_us = T0TC;

    /* Distance (cm) = (Time_us * 0.0343) / 2 */
    return ((float)pulse_width_us * 0.0343f) / 2.0f;
}

/* ============================================================================
 * RTOS TICK HOOK (Called automatically every RTOS system tick)
 * ============================================================================ */
void os_tick_hook(void) {
    sys_tick_count++;
}

/* ============================================================================
 * RTOS TASKS
 * ============================================================================ */

/* Task 1: Ultrasonic Sensor Task (Priority 3 - Highest) */
__task void Ultrasonic_Task(void) {
    float dist;
    for (;;) {
        dist = Measure_Distance_CM();

        os_mut_wait(&data_mutex, 0xFFFF);
        current_distance = dist;
        OBSTACLE_FLAG = (dist <= SAFE_DISTANCE_CM) ? true : false;
        os_mut_release(&data_mutex);

        /* Wake Motor and Alert tasks immediately */
        os_evt_set(0x0001, tsk_motor);
        os_evt_set(0x0001, tsk_alert);

        os_dly_wait(ULTRASONIC_TICKS);
    }
}

/* Task 2: Motor Control Task (Priority 2) */
__task void Motor_Task(void) {
    bool obstacle;
    for (;;) {
        /* Wait for sensor trigger or timeout after 2 ticks */
        os_evt_wait_or(0x0001, 2);

        os_mut_wait(&data_mutex, 0xFFFF);
        obstacle = OBSTACLE_FLAG;
        os_mut_release(&data_mutex);

        if (obstacle) {
            /* Immediate Fail-Safe Stop (Active-Low: HIGH = OFF) */
            IOSET1 = MOTOR_PIN;
            motor_active = false;
        } else {
            /* Safe to Run (Active-Low: LOW = ON) */
            IOCLR1 = MOTOR_PIN;
            motor_active = true;
        }
    }
}

/* Task 3: Audio-Visual Alert Task (Priority 2) */
__task void Alert_Task(void) {
    bool obstacle;
    for (;;) {
        os_evt_wait_or(0x0001, 2);

        os_mut_wait(&data_mutex, 0xFFFF);
        obstacle = OBSTACLE_FLAG;
        os_mut_release(&data_mutex);

        if (obstacle) {
            IOSET1 = (LED_PIN | BUZZER_PIN); // Danger ON
        } else {
            IOCLR1 = (LED_PIN | BUZZER_PIN); // Danger OFF
        }
    }
}

/* Task 4: Circular Event Logger Task (Priority 1 - Lowest) */
__task void Logger_Task(void) {
    for (;;) {
        os_mut_wait(&data_mutex, 0xFFFF);

        log_buffer[log_head].timestamp_ticks   = sys_tick_count;
        log_buffer[log_head].distance_cm       = current_distance;
        log_buffer[log_head].obstacle_detected = OBSTACLE_FLAG;
        log_buffer[log_head].motor_running     = motor_active;

        log_head = (log_head + 1) % LOG_BUFFER_SIZE;
        if (log_count < LOG_BUFFER_SIZE) {
            log_count++;
        }

        os_mut_release(&data_mutex);

        os_dly_wait(LOGGER_TICKS);
    }
}

/* Init Task: Spawns all application tasks and deletes itself */
__task void Init_Task(void) {
    os_mut_init(&data_mutex);

    tsk_ultrasonic = os_tsk_create(Ultrasonic_Task, 3); // Highest Priority
    tsk_motor      = os_tsk_create(Motor_Task, 2);      // Medium Priority
    tsk_alert      = os_tsk_create(Alert_Task, 2);      // Medium Priority
    tsk_logger     = os_tsk_create(Logger_Task, 1);     // Lowest Priority

    os_tsk_delete_self();
}

/* ============================================================================
 * MAIN ENTRY POINT
 * ============================================================================ */
int main(void) {
    Hardware_Init();
    os_sys_init(Init_Task);
    while (1);
}
