#include <Arduino.h>
#include <hardware/pio.h>
#include <hardware/pio_instructions.h>
#include <hardware/irq.h>
#include <pico/stdlib.h>

// PIO clock: 125 MHz / 125 = 1 MHz, so one PIO cycle is 1 us.
static constexpr float PIO_CLOCK_DIV = 125.0f;

// Fixed part of one step period when the countdown is zero.
//   5 us direction setup + 5 us STEP high + 1 us low + 6 us overhead = 17 us.
// The CPU sends (interval_us - FIXED_OVERHEAD_US) as the 31-bit count.
static constexpr uint32_t FIXED_OVERHEAD_US = 17;

// 31 bits of the command word are available for the delay.
static constexpr uint32_t MAX_DELAY_US = 0x7FFFFFFF;

static constexpr uint STEP_PIN = 18;
static constexpr uint DIR_PIN = 19;

static constexpr long DEMO_TARGET_POSITION = 1000;

static PIO pio = pio0;
static uint sm = 0;

static volatile uint32_t isrCalls = 0;

// About 25 samples for the ~0.5 s move to 1000 steps.
static constexpr uint32_t SAMPLE_INTERVAL_MS = 20;
static uint32_t moveStartMs = 0;
static uint32_t lastSampleMs = 0;

// ---------------------------------------------------------------------------
// PIO program
//
// Command word: bit 0 = direction, bits 31:1 = delay in microseconds.
//
//   0: pull block
//   1: out y, 1              y = direction
//   2: out x, 31             x = delay
//   3: mov pins, y           drive DIR
//   4: nop [3]               5 us direction setup
//   5: set pins, 1           STEP high
//   6: nop [3]               5 us pulse
//   7: set pins, 0           STEP low
//   8: irq nowait 0          ask the CPU for the next command
//   9: jmp x--, 9            count down the remaining time
//  10: jmp 0                 fetch the next command
// ---------------------------------------------------------------------------
static uint16_t programInstructions[11];

static pio_program_t stepperProgram = {
    programInstructions,
    11,
    -1,
};

static void buildProgram()
{
    programInstructions[0] = (uint16_t)pio_encode_pull(false, true);
    programInstructions[1] = (uint16_t)pio_encode_out(pio_y, 1);
    programInstructions[2] = (uint16_t)pio_encode_out(pio_x, 31);
    programInstructions[3] = (uint16_t)pio_encode_mov(pio_pins, pio_y);
    programInstructions[4] = (uint16_t)(pio_encode_nop() | pio_encode_delay(3));
    programInstructions[5] = (uint16_t)pio_encode_set(pio_pins, 1);
    programInstructions[6] = (uint16_t)(pio_encode_nop() | pio_encode_delay(3));
    programInstructions[7] = (uint16_t)pio_encode_set(pio_pins, 0);
    programInstructions[8] = (uint16_t)pio_encode_irq_set(false, 0);
    programInstructions[9] = (uint16_t)pio_encode_jmp_x_dec(9);
    programInstructions[10] = (uint16_t)pio_encode_jmp(0);
}

// ---------------------------------------------------------------------------
// Minimal AccelStepper-style motion profile.
//
// The PIO owns the step timing. The CPU only runs onIrq() after each step,
// updates the profile, and pushes the next interval + direction.
// ---------------------------------------------------------------------------
class PioStepper
{
public:
    void begin(PIO pio, uint sm, long startPosition = 0)
    {
        this->pio = pio;
        this->sm = sm;

        maxSpeed = 3000.0f;
        acceleration = 20000.0f;
        cmin = 1000000.0f / maxSpeed;
        c0 = 0.676f * sqrtf(2.0f / acceleration) * 1000000.0f;

        position = startPosition;
        target = startPosition;
        speed = 0.0f;
        n = 0;
        cn = c0;
        direction = true;
        futureDirection = true;
        lastDirection = true;
        moving = false;
        irqCount = 0;
    }

    void moveTo(long newTarget)
    {
        noInterrupts();
        target = newTarget;

        if (position == target)
        {
            moving = false;
            interrupts();
            return;
        }

        if (!moving)
        {
            n = 0;
            speed = 0.0f;
            direction = (target > position);
            computeNewSpeed();

            // Re-enable PIO IRQs, clearing any flag left while idle.
            pio_interrupt_clear(pio, 0);
            pio_set_irq0_source_enabled(pio, pis_interrupt0, true);

            moving = true;
            pushCommand();
        }

        interrupts();
    }

    /// @brief Decelerate to a stop using the current speed/acceleration.
    ///
    /// The target is moved to the braking distance, so the normal profile
    /// decelerates into it. The step already queued in the PIO still runs;
    /// the new target applies from the next IRQ onward.
    void stop()
    {
        noInterrupts();

        if (moving)
        {
            float v = fabsf(speed);
            long stepsToStop = (long)((v * v) / (2.0f * acceleration)) + 1;
            target = position + (lastDirection ? stepsToStop : -stepsToStop);
        }

        interrupts();
    }

    void onIrq()
    {
        irqCount++;

        // Every IRQ corresponds to one completed step. Count it before
        // checking moving/target, so a step that was already queued or in
        // flight when a stop was requested is not lost from the position.
        position += lastDirection ? 1 : -1;
        direction = lastDirection;

        if (!moving)
        {
            pio_set_irq0_source_enabled(pio, pis_interrupt0, false);
            return;
        }

        if (position == target)
        {
            moving = false;

            // No IRQs are needed while idle. Disabling the source also
            // prevents a stale PIO flag from interrupting during the pause.
            pio_set_irq0_source_enabled(pio, pis_interrupt0, false);

            return; // Do not queue a command; the PIO blocks on pull.
        }

        computeNewSpeed();
        pushCommand();
    }

    long getPosition() const { return position; }
    long getTarget() const { return target; }
    bool isMoving() const { return moving; }
    uint32_t getIrqCount() const { return irqCount; }
    float getSpeed() const { return speed; }
    float getStepIntervalUs() const { return stepInterval; }
    float getMaxSpeed() const { return maxSpeed; }

private:
    void pushCommand()
    {
        uint32_t delay = 0;
        if (stepInterval > (float)FIXED_OVERHEAD_US)
        {
            delay = (uint32_t)(stepInterval - (float)FIXED_OVERHEAD_US);
        }
        if (delay > MAX_DELAY_US)
        {
            delay = MAX_DELAY_US;
        }

        uint32_t command = (delay << 1) | (futureDirection ? 1u : 0u);
        lastDirection = futureDirection;
        pio_sm_put_blocking(pio, sm, command);
    }

    void computeNewSpeed()
    {
        long distanceTo = target - position;
        long stepsToStop = (long)((speed * speed) / (2.0f * acceleration));

        if (distanceTo == 0 && stepsToStop <= 1)
        {
            stepInterval = 0.0f;
            speed = 0.0f;
            n = 0;
            return;
        }

        if (distanceTo > 0)
        {
            if (n > 0)
            {
                if ((stepsToStop >= distanceTo) || (direction == false))
                {
                    n = -stepsToStop;
                }
            }
            else if (n < 0)
            {
                if ((stepsToStop < distanceTo) && (direction == true))
                {
                    n = -n;
                }
            }
        }
        else if (distanceTo < 0)
        {
            if (n > 0)
            {
                if ((stepsToStop >= -distanceTo) || (direction == true))
                {
                    n = -stepsToStop;
                }
            }
            else if (n < 0)
            {
                if ((stepsToStop < -distanceTo) && (direction == false))
                {
                    n = -n;
                }
            }
        }

        if (n == 0)
        {
            cn = c0;
            futureDirection = (distanceTo > 0);
        }
        else
        {
            cn = cn - ((2.0f * cn) / ((4.0f * n) + 1.0f));
            if (cn < cmin)
            {
                cn = cmin;
            }
        }

        n++;
        stepInterval = cn;
        speed = 1000000.0f / cn;
        if (direction == false)
        {
            speed = -speed;
        }
    }

    PIO pio = pio0;
    uint sm = 0;

    volatile long position = 0;
    volatile long target = 0;
    volatile bool moving = false;
    volatile uint32_t irqCount = 0;

    float maxSpeed = 3000.0f;
    float acceleration = 20000.0f;
    float speed = 0.0f;
    float c0 = 0.0f;
    float cmin = 0.0f;
    float cn = 0.0f;
    float stepInterval = 0.0f;

    long n = 0;
    bool direction = true;
    bool futureDirection = true;
    bool lastDirection = true;
};

static PioStepper stepper;

void pioIrqHandler()
{
    isrCalls++;

    if (pio0->irq & 1u)
    {
        pio_interrupt_clear(pio0, 0);
        stepper.onIrq();
    }
}

static void printSample(uint32_t elapsedMs)
{
    noInterrupts();
    long pos = stepper.getPosition();
    float intervalUs = stepper.getStepIntervalUs();
    float speed = fabsf(stepper.getSpeed());
    interrupts();

    float maxSpeed = stepper.getMaxSpeed();
    int bar = maxSpeed > 0.0f ? (int)(speed / maxSpeed * 40.0f) : 0;
    if (bar < 0)
    {
        bar = 0;
    }
    else if (bar > 40)
    {
        bar = 40;
    }

    char graph[41];
    for (int i = 0; i < 40; i++)
    {
        graph[i] = (i < bar) ? '#' : ' ';
    }
    graph[40] = '\0';

    Serial.printf("t=%4lums pos=%4ld interval=%5luus speed=%4lu |%s|\r\n",
                  (unsigned long)elapsedMs,
                  pos,
                  (unsigned long)intervalUs,
                  (unsigned long)speed,
                  graph);
}

void setup()
{
    Serial.begin(115200);
    delay(500);

    buildProgram();

    pio = pio0;
    sm = (uint)pio_claim_unused_sm(pio, true);
    uint offset = pio_add_program(pio, &stepperProgram);

    pio_sm_config config = pio_get_default_sm_config();
    sm_config_set_wrap(&config, offset, offset + stepperProgram.length - 1);
    sm_config_set_set_pins(&config, STEP_PIN, 1);
    sm_config_set_out_pins(&config, DIR_PIN, 1);
    sm_config_set_clkdiv(&config, PIO_CLOCK_DIV);

    pio_gpio_init(pio, STEP_PIN);
    pio_gpio_init(pio, DIR_PIN);
    pio_sm_set_consecutive_pindirs(pio, sm, STEP_PIN, 1, true);
    pio_sm_set_consecutive_pindirs(pio, sm, DIR_PIN, 1, true);

    pio_sm_init(pio, sm, offset, &config);
    pio_sm_set_enabled(pio, sm, true);

    pio_interrupt_clear(pio, 0);
    pio0->fdebug = 0xFFFFFFFFu; // clear sticky stall flags
    pio_set_irq0_source_enabled(pio, pis_interrupt0, true);
    irq_set_exclusive_handler(PIO0_IRQ_0, pioIrqHandler);
    irq_set_enabled(PIO0_IRQ_0, true);

    stepper.begin(pio, sm, 0);

    Serial.print("PIO stepper timer ready\r\n");
    Serial.printf("step period = %lu us + delay\r\n", (unsigned long)FIXED_OVERHEAD_US);
    Serial.printf("move target = %ld steps\r\n", DEMO_TARGET_POSITION);
    Serial.print("t_ms  pos  interval_us speed  curve (0..3000 steps/s)\r\n");

    stepper.moveTo(DEMO_TARGET_POSITION);

    moveStartMs = millis();
    lastSampleMs = moveStartMs;
}

void loop()
{
    static bool wasMoving = true;
    static bool doneLogged = false;

    if (!doneLogged && wasMoving && !stepper.isMoving())
    {
        doneLogged = true;

        Serial.printf("move done: pos=%ld target=%ld irq=%lu isr=%lu\r\n",
                      stepper.getPosition(),
                      stepper.getTarget(),
                      (unsigned long)stepper.getIrqCount(),
                      (unsigned long)isrCalls);
    }

    wasMoving = stepper.isMoving();

    if (!doneLogged && stepper.isMoving() && (millis() - lastSampleMs >= SAMPLE_INTERVAL_MS))
    {
        lastSampleMs = millis();
        printSample(lastSampleMs - moveStartMs);
    }

    if (doneLogged)
    {
        delay(1000);
    }
}
