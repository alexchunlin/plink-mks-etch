#include <Arduino.h>
#include <FastAccelStepper.h>

// ── Pin assignments ──────────────────────────────────────────────────────────
// Wire the Servo42C connector: V+ → 5V/VIN, GND → GND, EN → EN_PIN (or tie
// LOW permanently to always-enable), STP → STEP_PIN, DIR → DIR_PIN.
// COM pin on the Servo42C ties to the same voltage as EN/STP/DIR logic — 3.3V
// on the Plink, which the Servo42C accepts natively.
//
// Plink GPIO header (ESP32-S3):
//   Motor X  →  STEP: GPIO37   DIR: GPIO39
//   Motor Y  →  STEP: GPIO35   DIR: GPIO36   (add later)

static constexpr int STEP_PIN = 37;
static constexpr int DIR_PIN  = 39;
// EN pin is optional — tie it to GND to keep the driver permanently enabled,
// or wire to a GPIO and call stepper->setEnablePin(EN_PIN).
// static constexpr int EN_PIN = 38;

// ── Motion parameters ────────────────────────────────────────────────────────
// Servo42C default microstepping is 16 — change to match your menu setting.
static constexpr int   MICROSTEPS       = 32;
static constexpr int   STEPS_PER_REV    = 200 * MICROSTEPS;

// Speed levels for the interactive test (steps/s)
static constexpr uint32_t SPEED_LEVELS[]  = {800, 1600, 3200, 6400, 12800, 20000, 50000, 100000, 150000, 200000};
static constexpr int      SPEED_LEVEL_MAX = sizeof(SPEED_LEVELS) / sizeof(SPEED_LEVELS[0]) - 1;

// Acceleration levels for the interactive test (steps/s²)
static constexpr uint32_t ACCEL_LEVELS[]  = {500, 2000, 8000, 32000, 128000, 512000, 750000, 1000000};
static constexpr int      ACCEL_LEVEL_MAX = sizeof(ACCEL_LEVELS) / sizeof(ACCEL_LEVELS[0]) - 1;

// ── Globals ──────────────────────────────────────────────────────────────────
FastAccelStepperEngine engine;
FastAccelStepper*      stepper = nullptr;

int     speedLevel    = 2;          // index into SPEED_LEVELS[]
int     accelLevel    = 2;          // index into ACCEL_LEVELS[]
bool    running       = false;
bool    dirForward    = true;

// ── Helpers ──────────────────────────────────────────────────────────────────

static void printStatus()
{
    Serial.printf("  speed level : %d  (%lu steps/s  ≈ %.1f RPM)\n",
                  speedLevel,
                  SPEED_LEVELS[speedLevel],
                  (float)SPEED_LEVELS[speedLevel] / STEPS_PER_REV * 60.0f);
    Serial.printf("  accel level : %d  (%lu steps/s²)\n",
                  accelLevel,
                  ACCEL_LEVELS[accelLevel]);
    Serial.printf("  direction   : %s\n", dirForward ? "FORWARD" : "REVERSE");
    Serial.printf("  position    : %ld steps\n", stepper->getCurrentPosition());
    Serial.printf("  running     : %s\n", stepper->isRunning() ? "yes" : "no");
}

static void printHelp()
{
    Serial.println();
    Serial.println("─────────────────────────────────────────────────");
    Serial.println(" MKS Servo42C / MotorGo Plink  —  Step/Dir test");
    Serial.println("─────────────────────────────────────────────────");
    Serial.println("  f        run FORWARD continuously");
    Serial.println("  b        run BACKWARD continuously");
    Serial.println("  s        stop (decelerate to 0)");
    Serial.println("  +        increase speed level");
    Serial.println("  -        decrease speed level");
    Serial.println("  ]        increase acceleration level");
    Serial.println("  [        decrease acceleration level");
    Serial.println("  1–5      move N × STEPS_PER_REV forward");
    Serial.println("  r        acceleration RAMP test (slow→fast→slow)");
    Serial.println("  z        zero position counter");
    Serial.println("  ?        show this help + current status");
    Serial.println("─────────────────────────────────────────────────");
    printStatus();
    Serial.println();
}

static void applySpeed()
{
    stepper->setSpeedInHz(SPEED_LEVELS[speedLevel]);
    Serial.printf("[speed] level %d → %lu steps/s  (%.1f RPM)\n",
                  speedLevel,
                  SPEED_LEVELS[speedLevel],
                  (float)SPEED_LEVELS[speedLevel] / STEPS_PER_REV * 60.0f);
}

static void applyAccel()
{
    stepper->setAcceleration(ACCEL_LEVELS[accelLevel]);
    Serial.printf("[accel] level %d → %lu steps/s²\n",
                  accelLevel,
                  ACCEL_LEVELS[accelLevel]);
}

static void runContinuous(bool forward)
{
    dirForward = forward;
    stepper->setSpeedInHz(SPEED_LEVELS[speedLevel]);
    stepper->setAcceleration(ACCEL_LEVELS[accelLevel]);
    if (forward)
        stepper->runForward();
    else
        stepper->runBackward();
    running = true;
    Serial.printf("[run] %s at %lu steps/s\n",
                  forward ? "FORWARD" : "BACKWARD",
                  SPEED_LEVELS[speedLevel]);
}

static void stopMotor()
{
    stepper->stopMove();
    running = false;
    Serial.println("[stop] decelerating to 0");
}

static void moveRevolutions(int revs)
{
    int32_t steps = (int32_t)revs * STEPS_PER_REV;
    stepper->setSpeedInHz(SPEED_LEVELS[speedLevel]);
    stepper->setAcceleration(ACCEL_LEVELS[accelLevel]);
    stepper->move(steps);
    running = true;
    Serial.printf("[move] %d rev  =  %ld steps  at %lu steps/s\n",
                  revs, steps, SPEED_LEVELS[speedLevel]);
}

static void rampTest()
{
    Serial.println("[ramp] slow → fast → slow  (5 revolutions)");
    const int32_t totalSteps = 5 * STEPS_PER_REV;
    stepper->setSpeedInHz(SPEED_LEVELS[SPEED_LEVEL_MAX]);
    stepper->setAcceleration(ACCEL_LEVELS[accelLevel]);
    stepper->move(totalSteps);
    running = true;
}

// ── Arduino entry points ─────────────────────────────────────────────────────

void setup()
{
    Serial.begin(115200);
    while (!Serial) { delay(10); }
    delay(500);

    Serial.println("\n[init] FastAccelStepper engine starting...");

    engine.init();
    stepper = engine.stepperConnectToPin(STEP_PIN);

    if (!stepper)
    {
        Serial.printf("[ERROR] could not attach stepper to GPIO %d — "
                      "check pin is not reserved\n", STEP_PIN);
        return;
    }

    stepper->setDirectionPin(DIR_PIN);
    // stepper->setEnablePin(EN_PIN);
    // stepper->setAutoEnable(true);

    stepper->setSpeedInHz(SPEED_LEVELS[speedLevel]);
    stepper->setAcceleration(ACCEL_LEVELS[accelLevel]);

    Serial.printf("[init] STEP → GPIO%d   DIR → GPIO%d\n", STEP_PIN, DIR_PIN);
    Serial.printf("[init] %d microsteps  →  %d steps/rev\n",
                  MICROSTEPS, STEPS_PER_REV);

    printHelp();
}

void loop()
{
    if (!Serial.available()) return;

    char c = Serial.read();

    // Drain any trailing CR/LF so they don't trigger extra commands
    while (Serial.available() && (Serial.peek() == '\r' || Serial.peek() == '\n'))
        Serial.read();

    switch (c)
    {
    case 'f': case 'F':
        runContinuous(true);
        break;

    case 'b': case 'B':
        runContinuous(false);
        break;

    case 's': case 'S':
        stopMotor();
        break;

    case '+':
        if (speedLevel < SPEED_LEVEL_MAX)
        {
            speedLevel++;
            applySpeed();
            if (running) runContinuous(dirForward);  // re-apply while running
        }
        else
            Serial.println("[speed] already at maximum");
        break;

    case '-':
        if (speedLevel > 0)
        {
            speedLevel--;
            applySpeed();
            if (running) runContinuous(dirForward);
        }
        else
            Serial.println("[speed] already at minimum");
        break;

    case ']':
        if (accelLevel < ACCEL_LEVEL_MAX)
        {
            accelLevel++;
            applyAccel();
        }
        else
            Serial.println("[accel] already at maximum");
        break;

    case '[':
        if (accelLevel > 0)
        {
            accelLevel--;
            applyAccel();
        }
        else
            Serial.println("[accel] already at minimum");
        break;

    case '1': moveRevolutions(1); break;
    case '2': moveRevolutions(2); break;
    case '3': moveRevolutions(3); break;
    case '4': moveRevolutions(4); break;
    case '5': moveRevolutions(5); break;

    case 'r': case 'R':
        rampTest();
        break;

    case 'z': case 'Z':
        stepper->setCurrentPosition(0);
        Serial.println("[zero] position counter reset to 0");
        break;

    case '?': case 'h': case 'H':
        printHelp();
        break;

    default:
        // Silently ignore whitespace; report unknown printable chars
        if (c > 0x20)
            Serial.printf("[?] unknown command '%c' — press ? for help\n", c);
        break;
    }

    // Print position whenever a move completes
    static bool wasRunning = false;
    if (wasRunning && !stepper->isRunning())
    {
        running = false;
        Serial.printf("[done] stopped at position %ld steps\n",
                      stepper->getCurrentPosition());
    }
    wasRunning = stepper->isRunning();
}
