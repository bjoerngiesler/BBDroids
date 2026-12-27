// ServoTool: set up and test serial bus servos (Feetech / WaveShare ST and SC series) with LibBB's
// generic servo classes. Same interface the droids use, so what works here works there.
//
// Typical session with a new servo: "scan" (finds it at whatever baud rate it has), "setbaud <id> 1000000",
// "setid <id> <new id>", then "move <new id> 30" and "info <new id>".

#include <Arduino.h>
#include <BBFeetechServos.h>
#include <vector>

using namespace bb;

#if !defined(SERVO_BAUD)
#define SERVO_BAUD 1000000
#endif

static SerialServoBusPort port(Serial1, SERVO_BAUD);
static FeetechServoFactory bus(port);
static ServoBusSetup& setup_ = *bus.setup();

static void say(const String& s) { Serial.println(s); }
static String f2(float v, int digits = 2) { return isnan(v) ? String("-") : String(v, digits); }

static const char* resultText(Result r) {
  switch(r) {
  case RES_OK: return "OK";
  case RES_COMMON_NOT_IN_LIST: return "no servo with that ID answers";
  case RES_COMMON_DUPLICATE_IN_LIST: return "another servo already has that ID";
  case RES_CMD_INVALID_ARGUMENT: return "invalid argument";
  case RES_SUBSYS_HW_DEPENDENCY_MISSING: return "not supported by this servo";
  case RES_SUBSYS_COMM_ERROR: return "no or bad answer";
  case RES_SUBSYS_WRONG_MODE: return "wrong mode";
  default: return "error";
  }
}

// Runs a setup function with the factory paused and reports the result.
static Result inSetup(std::function<Result()> fn) {
  setup_.beginSetup();
  Result r = fn();
  setup_.endSetup();
  say(resultText(r));
  return r;
}

// Servo object for an ID, created on first use with the family read from its model number.
static FeetechServo* servoFor(int id) {
  FeetechServo* s = static_cast<FeetechServo*>(bus.servoWithID((uint8_t)id));
  if(s) return s;
  FeetechFamily fam = FEETECH_STS; int model = -1; const char* name = "?"; bool guessed = true;
  setup_.beginSetup();
  bool ok = bus.identify((uint8_t)id, fam, model, name, guessed);
  setup_.endSetup();
  if(!ok) { say(String("Servo ") + id + " doesn't answer at " + port.baud() + " baud."); return nullptr; }
  s = bus.create((uint8_t)id, fam);
  if(s) say(String("Using servo ") + id + ": model " + model + " (" + name + (guessed ? ", family guessed: STS" : "") + ")");
  return s;
}

static void printInfo(FeetechServo* s) {
  say(String("Servo ") + s->id() + (s->family() == FEETECH_STS ? " (STS)" : " (SCS)") + (s->available() ? "" : " NOT ANSWERING"));
  say(String("  position ") + f2(s->present()) + " deg (raw " + s->presentRaw() + "), goal " + f2(s->goal()) +
      ", velocity " + f2(s->presentVelocity(), 1) + " deg/s" + (s->isMoving() ? ", moving" : ""));
  say(String("  load ") + f2(s->load(), 3) + ", current " + f2(s->current(), 3) + " A, voltage " + f2(s->voltage(), 1) +
      " V, temperature " + f2(s->temperature(), 0) + " C");
  say(String("  torque ") + (s->torque() ? "on" : "off") + ", torque limit " + f2(s->torqueLimit()) +
      ", status flags 0x" + String(s->statusFlags(), HEX) + ", failed reads " + s->failedReads());
}

static void help() {
  say("ServoTool: Feetech / WaveShare serial bus servos (ST3215, ST3215-HS, SC09, ...)");
  say("  bus <baud>                    bus baud rate (now " + String(port.baud()) + ")");
  say("  scan [<baud>...]              find servos at all (or the given) baud rates");
  say("  ping <id>");
  say("  info <id>                     position, load, current, voltage, temperature");
  say("  move <id> <deg> [<vel> <acc>] goal in degrees from the centre, deg/s, deg/s^2 (0 = maximum)");
  say("  torque <id> on|off");
  say("  limit <id> <share>            torque limit 0..1 (ST only)");
  say("  watch <id>                    print info every 0.5 s until a key is pressed");
  say("  setid <old> <new>             change the ID (refused if <new> is taken)");
  say("  setbaud <id> <baud>           change the servo's baud rate (then: bus <baud>)");
  say("  centre <id>                   store the present position as centre (ST only)");
  say("  limits <id> <min> <max>       angle limits in the servo, degrees from the centre");
  say("  reg <id> <addr> <len>         read registers");
  say("  regw <id> <addr> <byte>...    write registers");
  say("Baud rates: 1000000 500000 250000 128000 115200 76800 57600 38400.");
}

static std::vector<String> split(const String& line) {
  std::vector<String> words;
  String w;
  for(size_t i = 0; i < line.length(); i++) {
    char c = line[i];
    if(c == ' ' || c == '\t') { if(w.length()) { words.push_back(w); w = ""; } }
    else w += c;
  }
  if(w.length()) words.push_back(w);
  return words;
}

static void command(const std::vector<String>& w) {
  if(w.empty()) return;
  const String& c = w[0];
  auto n = w.size();
  auto argc = [&](size_t lo, size_t hi) { if(n - 1 < lo || n - 1 > hi) { say("Wrong number of arguments."); return false; } return true; };

  if(c == "help") { help(); return; }
  if(c == "bus") {
    if(!argc(1, 1)) return;
    unsigned long b = w[1].toInt();
    bool known = false;
    for(unsigned long s: setup_.supportedBauds()) if(s == b) known = true;
    if(!known) { say("Unsupported baud rate."); return; }
    port.setBaud(b);
    say(String("Bus at ") + b + " baud.");
    return;
  }
  if(c == "scan") {
    std::vector<unsigned long> bauds;
    for(size_t i = 1; i < n; i++) bauds.push_back(w[i].toInt());
    std::vector<ServoBusFound> found;
    setup_.beginSetup();
    setup_.scan(found, bauds, 0, 253, [](unsigned long b) { say(String("Scanning at ") + b + " baud..."); });
    setup_.endSetup();
    for(auto& f: found)
      say(String("  id ") + f.id + " at " + f.baud + " baud, model " + f.model + " (" + f.modelName + (f.familyGuessed ? ", family guessed" : "") + ")");
    say(String(found.size()) + " servos found.");
    return;
  }
  if(c == "ping") {
    if(!argc(1, 1)) return;
    setup_.beginSetup(); bool ok = setup_.ping(w[1].toInt()); setup_.endSetup();
    say(ok ? "Answers." : "No answer.");
    return;
  }
  if(c == "info" || c == "watch") {
    if(!argc(1, 1)) return;
    FeetechServo* s = servoFor(w[1].toInt());
    if(!s) return;
    for(int i = 0; i < 3; i++) { bus.step(); delay(10); }
    printInfo(s);
    if(c == "watch") {
      while(Serial.available()) Serial.read();
      while(!Serial.available()) {
        unsigned long t = millis();
        while(millis() - t < 500) { bus.step(); delay(10); }
        printInfo(s);
      }
      while(Serial.available()) Serial.read();
    }
    return;
  }
  if(c == "move") {
    if(n != 3 && n != 5) { say("Wrong number of arguments."); return; }
    FeetechServo* s = servoFor(w[1].toInt());
    if(!s) return;
    Result r = n == 5 ? s->setGoal(w[2].toFloat(), w[3].toFloat(), w[4].toFloat()) : s->setGoal(w[2].toFloat());
    say(resultText(r));
    return;
  }
  if(c == "torque") {
    if(!argc(2, 2)) return;
    FeetechServo* s = servoFor(w[1].toInt());
    if(s) say(resultText(s->setTorque(w[2] == "on")));
    return;
  }
  if(c == "limit") {
    if(!argc(2, 2)) return;
    FeetechServo* s = servoFor(w[1].toInt());
    if(s) say(resultText(s->setTorqueLimit(w[2].toFloat())));
    return;
  }
  if(c == "setid") {
    if(!argc(2, 2)) return;
    int a = w[1].toInt(), b = w[2].toInt();
    if(inSetup([&]() { return setup_.setServoID(a, b); }) == RES_OK) bus.removeServo(a);
    return;
  }
  if(c == "setbaud") {
    if(!argc(2, 2)) return;
    int id = w[1].toInt();
    if(inSetup([&]() { return setup_.setServoBaud(id, w[2].toInt()); }) == RES_OK) {
      bus.removeServo(id);
      say(String("Servo ") + id + " now talks at " + w[2] + " baud; \"bus " + w[2] + "\" to reach it.");
    }
    return;
  }
  if(c == "centre" || c == "center") {
    if(!argc(1, 1)) return;
    int id = w[1].toInt();
    inSetup([&]() { return setup_.setCentreHere(id); });
    return;
  }
  if(c == "limits") {
    if(!argc(3, 3)) return;
    int id = w[1].toInt();
    inSetup([&]() { return setup_.setAngleLimits(id, w[2].toFloat(), w[3].toFloat()); });
    return;
  }
  if(c == "reg") {
    if(!argc(3, 3)) return;
    int len = w[3].toInt();
    if(len < 1 || len > 32) { say("Length 1..32."); return; }
    uint8_t d[32];
    setup_.beginSetup();
    Result r = setup_.readRegisters(w[1].toInt(), w[2].toInt(), d, len);
    setup_.endSetup();
    if(r != RES_OK) { say(resultText(r)); return; }
    int addr = w[2].toInt();
    for(int i = 0; i < len; i++) say(String("  ") + (addr + i) + ": " + d[i] + " (0x" + String(d[i], HEX) + ")");
    return;
  }
  if(c == "regw") {
    if(n < 4 || n > 12) { say("Wrong number of arguments."); return; }
    uint8_t d[8];
    for(size_t i = 3; i < n; i++) d[i - 3] = (uint8_t)w[i].toInt();
    int id = w[1].toInt(), addr = w[2].toInt();
    inSetup([&]() { return setup_.writeRegisters(id, addr, d, n - 3); });
    return;
  }
  say("Unknown command; \"help\" lists them.");
}

void setup() {
  Serial.begin(115200);
  unsigned long t = millis();
  while(!Serial && millis() - t < 3000);
#if defined(ARDUINO_ARCH_ESP32)
  Serial1.setRxBufferSize(512);
  Serial1.begin(SERVO_BAUD, SERIAL_8N1, SERVO_RX, SERVO_TX);
#else
  Serial1.begin(SERVO_BAUD);
  bus.setAsyncRead(false);
#endif
  help();
  Serial.print("> ");
}

void loop() {
  static String line;
  static unsigned long lastStep = 0;
  while(Serial.available()) {
    char c = Serial.read();
    if(c == '\r') continue;
    if(c == '\n') {
      Serial.println();
      command(split(line));
      line = "";
      Serial.print("> ");
    } else if(c == 8 || c == 127) {
      if(line.length()) { line.remove(line.length() - 1); Serial.print("\b \b"); }
    } else {
      line += c;
      Serial.print(c);
    }
  }
  if(millis() - lastStep >= 10) {   // 100 Hz
    lastStep = millis();
    bus.step();
  }
}
