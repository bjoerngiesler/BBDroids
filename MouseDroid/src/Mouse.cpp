#include "Mouse.h"
#include "Config.h"

Mouse Mouse::mouse;

// Hobby servos on the ESP32's LEDC (Arduino core 3): 50 Hz, 544..2400 us for 0..180 degrees.
static const uint32_t SERVO_HZ = 50, SERVO_BITS = 14, SERVO_MIN_US = 544, SERVO_MAX_US = 2400;
static void attachServo(uint8_t pin) { ledcAttach(pin, SERVO_HZ, SERVO_BITS); }
static void writeServo(uint8_t pin, float degrees) {
    float us = SERVO_MIN_US + degrees / 180.0f * (SERVO_MAX_US - SERVO_MIN_US);
    ledcWrite(pin, uint32_t(us * (1 << SERVO_BITS) / (1000000 / SERVO_HZ)));
}

// Servo directions: flip if the mouse drives backwards or steers the wrong way.
static const float SPEED_DIRECTION = -1;  // forward is below 90 degrees
static const float STEER_DIRECTION = 1;   // left is above 90 degrees

Result Mouse::initialize() {
    bb::printf("Initializing Mouse\n");
    name_ = "mouse";
    description_ = "Mouse droid";
    Serial1.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH); // off

    // Servos to neutral right away
    attachServo(STEER_SERVO_PIN); attachServo(DRIVE_SERVO_PIN);
    writeServo(STEER_SERVO_PIN, 90); writeServo(DRIVE_SERVO_PIN, 90);

    // --- BBRemotes ------------------------------------------------------------------------------------------
    // 1. The protocol (here ESP-NOW) and a receiver. The name is what remotes show when pairing.
    protocol_.init("MouseDroid");
    protocol_.setFirmwareVersion("1.0");  // your firmware's version: remotes and Monaco Deck show it
    // What Monaco Deck draws: the model name picks <name>/model.urdf (BBRemotes apps/models/MSE6, or your own of
    // that name in the app's model folder); the droid type is the fallback for a display without that model (it
    // then shows the generic model for steered droids, which is MSE6 as well).
    protocol_.setDroidType(DROID_TYPE_STEERED);
    protocol_.setModelName("MSE6");
    // protocol_.setBuilderId(42);   // your builder ID: other builders' remotes don't list this droid
    receiver_ = protocol_.createReceiver();
    if(receiver_ == nullptr) {
        bb::printf("Could not create receiver\n");
        return RES_SUBSYS_HW_DEPENDENCY_MISSING;
    }

    // 2. The droid's inputs, each with its default mix: which remote axis drives it, and how. The standard names
    //    (INPUT_NAME_SPEED, ...) tell the library these are drive inputs: they only follow the stick once it has
    //    been centered after boot or a lost link, so the droid never drives off with a deflected stick. (Other
    //    inputs can ask for that too: receiver_->setRequiresNeutralToArm(input, true).) A remote can change the
    //    mixes; they are stored on the droid.
    receiver_->addInput(INPUT_NAME_SPEED, speed_, {AXIS_JOY_V, INTERP_LIN_CENTERED_INV}); // stick forward = drive forward
    receiver_->addInput(INPUT_NAME_TURN_RATE, turnRate_, {AXIS_JOY_H, INTERP_LIN_CENTERED_INV}); // stick right = turn right

    // 3. Actions: what the droid can do besides driving. Remotes show them in a menu.
    //    Sounds: tracks 1..14 on the DFPlayer's SD card as triggers, track 15 (siren) repeated while held.
    ActionRegistry& a = receiver_->actions();
    ActionGroup& sounds = a.group("Sounds");
    for(int track = 1; track <= 14; track++) {
        sounds.addTrigger("Sound" + std::to_string(track), [this, track]() { playSound(track); });
    }
    sounds.addHold("Siren", [this](bool held) {
        bb::printf("Siren %s\n", held ? "on" : "off");
        if(!soundOK_) return;
        if(held) dfp.loop(15); else dfp.stop();
    });
    a.group("Mouse").addToggle("Lights", [](bool on) { digitalWrite(LED_PIN, on ? LOW : HIGH); });

    // 4. Parameters a remote can read and change
    ParameterGroup& drive = protocol_.parameters().group("Drive");
    drive.add("maxSpeed", maxSpeed_).range(0, 90).step(1).help("Drive servo deflection at full speed, degrees");
    drive.add("maxSteer", maxSteer_).range(0, 90).step(1).help("Steering servo deflection at full turn, degrees");
    protocol_.parameters().group("Sound").add("volume", volume_).range(0, 30).step(1).help("DFPlayer volume, 0..30")
        .onChange([this](bb::rmt::Parameter&, bb::rmt::Parameter::Source) { if(soundOK_) dfp.volume(volume_); });

    // 5. Keep pairing, mixes and parameters across restarts, in the ESP32's NVS. The protocol saves pairing and
    //    mixes by itself whenever they change, parameters when the remote saves them. Restore after adding inputs
    //    and parameters, so stored values replace the defaults.
    useNVSStorage(protocol_);
    protocol_.restore();

    // 6. What happens when the link is lost. Required: a receiver without it refuses to operate. The library has
    //    already set the inputs to 0 when this is called, so steering and drive go to neutral in step().
    protocol_.setCommTimeoutWatchdog(0.25, [](Protocol*, float s) { bb::printf("No remote for %.2f s: stopping\n", s); });
    // E-stop (both top buttons + Confirm on a Monaco remote): inputs to 0, latched until reset ("estop" below)
    receiver_->setEstopCallback([]() { bb::printf("E-STOP\n"); });
    // ---------------------------------------------------------------------------------------------------------

    return Subsystem::initialize();
}

Result Mouse::start(ConsoleStream *stream) {
    bb::printf("Starting Mouse... sound... ");
    if(dfp.begin(Serial1) == false) {
        bb::printf("failure.\n");
        soundOK_ = false;
    } else {
        delay(5);
        dfp.volume(volume_);
        delay(5);
        dfp.play(1);
        bb::printf("success.\n");
        soundOK_ = true;
    }
    return Subsystem::start(stream);
}

Result Mouse::stop(ConsoleStream *stream) {
    return Subsystem::stop(stream);
}

Result Mouse::step() {
    // Receives packets and updates the inputs (or sets them to 0 on timeout)
    protocol_.step();

    float steer = constrain(90 + STEER_DIRECTION * turnRate_ * maxSteer_, 0, 180);
    float drive = constrain(90 + SPEED_DIRECTION * speed_ * maxSpeed_, 0, 180);
    writeServo(STEER_SERVO_PIN, steer);
    writeServo(DRIVE_SERVO_PIN, drive);

    if(fabsf(steer - lastSteer_) >= 1 || fabsf(drive - lastDrive_) >= 1) {
        bb::printf("Speed: %.2f Turn: %.2f -> steer: %.0f drive: %.0f\n", speed_, turnRate_, steer, drive);
        lastSteer_ = steer; lastDrive_ = drive;
    }

    sendTelemetry();
    return RES_OK;
}

Result Mouse::handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream) {
    if(words.size() == 0) return RES_CMD_INVALID_ARGUMENT;

    if(words[0] == "play") {
        if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;
        dfp.play(words[1].toInt());
        return RES_OK;
    }
    if(words[0] == "estop") { // reset a latched E-stop; the sticks must be centered before the droid drives again
        receiver_->resetEstop();
        return RES_OK;
    }

    return Subsystem::handleConsoleCommand(words, stream);
}

void Mouse::playSound(int track) {
    bb::printf("Playing sound %d\n", track);
    if(soundOK_) dfp.play(track);
}

// Status for the remotes' display, ten times a second
Result Mouse::sendTelemetry() {
    static unsigned long lastTelemetryMS = 0;
    if(WRAPPEDDIFF(millis(), lastTelemetryMS, ULONG_MAX) <= 100) return RES_OK;
    lastTelemetryMS = millis();

    Telemetry telem;
    telem.overallStatus = (operationStatus_ == RES_OK) ? Telemetry::STATUS_OK : Telemetry::STATUS_ERROR;
    telem.batteryStatus = Telemetry::STATUS_NA;
    telem.driveStatus = Telemetry::STATUS_OK; // not that we could tell
    telem.servoStatus = Telemetry::STATUS_OK;
    telem.driveMode = Telemetry::DRIVE_VEL;
    telem.imuPitch = telem.imuRoll = telem.imuHeading = 0;
    telem.speed = 2.7 * speed_; // m/s; we have no odometry, so the roughest estimate: about 10 km/h at full stick
    // (The E-stop state goes out by itself.)

    if(protocol_.sendTelemetry(telem) == true) return RES_OK;
    return RES_SUBSYS_COMM_ERROR;
}
