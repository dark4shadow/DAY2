#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <EEPROM.h>
#include <ESPAsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <AsyncJson.h>
#include <ArduinoJson.h>
#include <Servo.h>

enum class Mode { AUTO, MANUAL };
enum class ConveyorState { IDLE, DETECT, MEASURE, SORT, UPDATE_UI, CALIBRATING, ERROR };

struct Counters {
  uint32_t small;
  uint32_t medium;
  uint32_t large;
  uint32_t unknown;
};

struct SystemConfig {
  uint16_t autoSpeedPwm;
  uint16_t manualSpeedPwm;
  uint16_t presenceThreshold;
  uint16_t laserThreshold;
  uint16_t sensorHeightMm;
  uint16_t sensorSpacingMm;
};

static constexpr size_t EEPROM_COUNTER_ADDR = 0;
static constexpr size_t EEPROM_CONFIG_ADDR  = EEPROM_COUNTER_ADDR + sizeof(Counters);
static constexpr size_t EEPROM_SIZE         = EEPROM_CONFIG_ADDR + sizeof(SystemConfig);

const SystemConfig DEFAULT_CONFIG{720, 512, 600, 100, 120, 80};

static constexpr uint8_t PIN_MOTOR_A_IN1 = D1;  // Motor A forward (PWM)
static constexpr uint8_t PIN_MOTOR_A_IN2 = D2;  // Motor A reverse (PWM)
static constexpr uint8_t PIN_MOTOR_B_IN1 = D5;  // Motor B forward (PWM)
static constexpr uint8_t PIN_MOTOR_B_IN2 = D6;  // Motor B reverse (PWM)
static constexpr uint8_t PIN_FRONT_PWM = D3;
static constexpr uint8_t PIN_REAR_PWM  = D7;

static constexpr uint8_t SENSOR_PRESENCE_A = A0;
static constexpr uint8_t SENSOR_PRESENCE_B = A0; // replace with actual pin
static constexpr uint8_t SENSOR_LASER      = A0; // replace with actual pin
static constexpr uint8_t SENSOR_WIDTH_1    = A0;
static constexpr uint8_t SENSOR_WIDTH_2    = A0;
static constexpr uint8_t SENSOR_WIDTH_3    = A0;

static constexpr uint8_t PIN_SERVO_LEFT  = D0;
static constexpr uint8_t PIN_SERVO_RIGHT = D8;
static constexpr uint8_t SERVO_LEFT_REST_ANGLE  = 90;
static constexpr uint8_t SERVO_LEFT_PUSH_ANGLE  = 40;
static constexpr uint8_t SERVO_RIGHT_REST_ANGLE = 90;
static constexpr uint8_t SERVO_RIGHT_PUSH_ANGLE = 140;
static constexpr uint16_t DIVERTER_PUSH_HOLD_MS     = 250;
static constexpr uint16_t DIVERTER_RETURN_SETTLE_MS = 200;

static constexpr uint32_t AUTO_STOP_TIMEOUT_MS = 10000;
static constexpr uint32_t CALIBRATION_MAX_MS   = 1800;
static constexpr uint16_t PWM_MAX = 1023;
static constexpr char WIFI_SSID[] = "SHAD";
static constexpr char WIFI_PASS[] = "yee12345";

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

Mode currentMode = Mode::AUTO;
ConveyorState machineState = ConveyorState::IDLE;
Counters counters{};
SystemConfig config = DEFAULT_CONFIG;
String currentCategory = "Unknown";
unsigned long lastActivityMs = 0;
unsigned long calibrationStartMs = 0;
bool conveyorRunning = false;
uint16_t currentSpeedPwm = 0;
bool currentDirectionForward = true;

Servo servoLeft;
Servo servoRight;

bool manualRunning = false;
bool manualReverse = false;
uint16_t manualTargetPwm = DEFAULT_CONFIG.manualSpeedPwm;

enum class DiverterType { NONE, LEFT, RIGHT };
enum class DiverterPhase { IDLE, PUSHING, RETURNING };

DiverterType activeDiverter = DiverterType::NONE;
DiverterPhase diverterPhase = DiverterPhase::IDLE;
unsigned long diverterPhaseStartMs = 0;

void persistCounters() {
  EEPROM.put(EEPROM_COUNTER_ADDR, counters);
  EEPROM.commit();
}

void persistConfig() {
  EEPROM.put(EEPROM_CONFIG_ADDR, config);
  EEPROM.commit();
}

void loadCounters() {
  EEPROM.get(EEPROM_COUNTER_ADDR, counters);
  if (counters.small == 0xFFFFFFFF) {
    counters = {};
  }
}

void loadConfig() {
  EEPROM.get(EEPROM_CONFIG_ADDR, config);
  if (config.autoSpeedPwm == 0xFFFF) {
    config = DEFAULT_CONFIG;
    persistConfig();
  }
  manualTargetPwm = config.manualSpeedPwm;
}

void applyMotorCommand(uint16_t pwm, bool forward) {
  uint16_t pwmValue = pwm > PWM_MAX ? PWM_MAX : pwm;

  auto driveMotor = [&](uint8_t pinForward, uint8_t pinReverse) {
    if (pwmValue == 0) {
      analogWrite(pinForward, 0);
      analogWrite(pinReverse, 0);
      digitalWrite(pinForward, LOW);
      digitalWrite(pinReverse, LOW);
      return;
    }
    if (forward) {
      analogWrite(pinForward, pwmValue);
      analogWrite(pinReverse, 0);
      digitalWrite(pinReverse, LOW);
    } else {
      analogWrite(pinReverse, pwmValue);
      analogWrite(pinForward, 0);
      digitalWrite(pinForward, LOW);
    }
  };

  driveMotor(PIN_MOTOR_A_IN1, PIN_MOTOR_A_IN2);
  driveMotor(PIN_MOTOR_B_IN1, PIN_MOTOR_B_IN2);

  conveyorRunning = pwmValue > 0;
  currentSpeedPwm = pwmValue;
  currentDirectionForward = forward;
}

void softStart(uint16_t targetPwm, bool forward = true, uint16_t step = 64, uint16_t delayMs = 50) {
  targetPwm = min<uint16_t>(targetPwm, PWM_MAX);
  for (uint16_t pwm = 0; pwm <= targetPwm; pwm = min<uint16_t>(pwm + step, targetPwm)) {
    applyMotorCommand(pwm, forward);
    delay(delayMs);
  }
}

void stopConveyor() {
  applyMotorCommand(0, currentDirectionForward);
}

uint16_t clampPwm(uint16_t value) {
  return value > PWM_MAX ? PWM_MAX : value;
}

void setConveyorSpeed(uint16_t targetPwm, bool forward = true) {
  targetPwm = clampPwm(targetPwm);
  applyMotorCommand(targetPwm, forward);
}

void applyConfigSpeed() {
  if (!conveyorRunning) {
    return;
  }
  if (currentMode == Mode::AUTO) {
    setConveyorSpeed(config.autoSpeedPwm, true);
  } else {
    setConveyorSpeed(manualTargetPwm, !manualReverse);
  }
}

void initServos() {
  servoLeft.attach(PIN_SERVO_LEFT);
  servoRight.attach(PIN_SERVO_RIGHT);
  servoLeft.write(SERVO_LEFT_REST_ANGLE);
  servoRight.write(SERVO_RIGHT_REST_ANGLE);
  activeDiverter = DiverterType::NONE;
  diverterPhase = DiverterPhase::IDLE;
  diverterPhaseStartMs = 0;
}

void startDiverter(DiverterType type) {
  activeDiverter = type;
  diverterPhase = DiverterPhase::PUSHING;
  diverterPhaseStartMs = millis();
  if (type == DiverterType::LEFT) {
    servoLeft.write(SERVO_LEFT_PUSH_ANGLE);
  } else if (type == DiverterType::RIGHT) {
    servoRight.write(SERVO_RIGHT_PUSH_ANGLE);
  }
}

bool stepDiverter() {
  if (diverterPhase == DiverterPhase::IDLE || activeDiverter == DiverterType::NONE) {
    return true;
  }

  unsigned long now = millis();

  if (diverterPhase == DiverterPhase::PUSHING && now - diverterPhaseStartMs >= DIVERTER_PUSH_HOLD_MS) {
    diverterPhase = DiverterPhase::RETURNING;
    diverterPhaseStartMs = now;
    if (activeDiverter == DiverterType::LEFT) {
      servoLeft.write(SERVO_LEFT_REST_ANGLE);
    } else if (activeDiverter == DiverterType::RIGHT) {
      servoRight.write(SERVO_RIGHT_REST_ANGLE);
    }
  } else if (diverterPhase == DiverterPhase::RETURNING && now - diverterPhaseStartMs >= DIVERTER_RETURN_SETTLE_MS) {
    diverterPhase = DiverterPhase::IDLE;
    activeDiverter = DiverterType::NONE;
    return true;
  }

  return false;
}

bool isObjectDetected() {
  int sensorA = analogRead(SENSOR_PRESENCE_A);
  int sensorB = analogRead(SENSOR_PRESENCE_B);
  return sensorA < config.presenceThreshold || sensorB < config.presenceThreshold;
}

bool isLaserHealthy() {
  int laserVal = analogRead(SENSOR_LASER);
  return laserVal > config.laserThreshold;
}

String classifyObject() {
  int width1 = analogRead(SENSOR_WIDTH_1);
  int width2 = analogRead(SENSOR_WIDTH_2);
  int width3 = analogRead(SENSOR_WIDTH_3);
  int avgWidth = (width1 + width2 + width3) / 3;
  float spacing = config.sensorSpacingMm == 0 ? 1.0f : static_cast<float>(config.sensorSpacingMm);
  float normalizedWidth = avgWidth * (static_cast<float>(config.sensorHeightMm) / spacing);

  if (normalizedWidth < 300.0f) {
    counters.small++;
    return "S";
  } else if (normalizedWidth < 700.0f) {
    counters.medium++;
    return "M";
  }
  counters.large++;
  return "L";
}

void sendStatusUpdate() {
  StaticJsonDocument<768> doc;
  doc["mode"] = currentMode == Mode::AUTO ? "AUTO" : "MANUAL";
  switch (machineState) {
    case ConveyorState::IDLE: doc["state"] = "IDLE"; break;
    case ConveyorState::DETECT: doc["state"] = "DETECT"; break;
    case ConveyorState::MEASURE: doc["state"] = "MEASURE"; break;
    case ConveyorState::SORT: doc["state"] = "SORT"; break;
    case ConveyorState::UPDATE_UI: doc["state"] = "UPDATE_UI"; break;
    case ConveyorState::CALIBRATING: doc["state"] = "CALIBRATING"; break;
    case ConveyorState::ERROR: doc["state"] = "ERROR"; break;
  }
  doc["category"] = currentCategory;
  doc["running"] = conveyorRunning;
  doc["counters"]["S"] = counters.small;
  doc["counters"]["M"] = counters.medium;
  doc["counters"]["L"] = counters.large;
  doc["counters"]["Unknown"] = counters.unknown;

  JsonObject configObj = doc.createNestedObject("config");
  configObj["autoSpeedPwm"] = config.autoSpeedPwm;
  configObj["manualSpeedPwm"] = config.manualSpeedPwm;
  configObj["presenceThreshold"] = config.presenceThreshold;
  configObj["laserThreshold"] = config.laserThreshold;
  configObj["sensorHeightMm"] = config.sensorHeightMm;
  configObj["sensorSpacingMm"] = config.sensorSpacingMm;

  JsonObject speedObj = doc.createNestedObject("speed");
  speedObj["current"] = currentSpeedPwm;
  speedObj["target"] = currentMode == Mode::AUTO ? config.autoSpeedPwm : manualTargetPwm;
  speedObj["direction"] = currentDirectionForward ? "forward" : "reverse";

  JsonObject manualObj = doc.createNestedObject("manual");
  manualObj["running"] = manualRunning;
  manualObj["reverse"] = manualReverse;
  manualObj["targetPwm"] = manualTargetPwm;

  String payload;
  serializeJson(doc, payload);
  ws.textAll(payload);
}

void enterErrorState(const char* reason) {
  machineState = ConveyorState::ERROR;
  stopConveyor();
  currentCategory = reason;
  sendStatusUpdate();
}

void startCalibration() {
  machineState = ConveyorState::CALIBRATING;
  calibrationStartMs = millis();
  stopConveyor();
  sendStatusUpdate();
}

void endCalibration() {
  machineState = ConveyorState::IDLE;
  calibrationStartMs = 0;
  sendStatusUpdate();
}

void handleStateMachine() {
  if (!isLaserHealthy()) {
    enterErrorState("LaserFault");
    return;
  }

  if (currentMode == Mode::MANUAL) {
    stepDiverter();
    if (manualRunning) {
      if (!conveyorRunning) {
        softStart(manualTargetPwm, !manualReverse);
      } else {
        setConveyorSpeed(manualTargetPwm, !manualReverse);
      }
    } else if (conveyorRunning) {
      stopConveyor();
    }
    return;
  }

  if (currentMode == Mode::AUTO && (millis() - lastActivityMs > AUTO_STOP_TIMEOUT_MS) && conveyorRunning) {
    stopConveyor();
    machineState = ConveyorState::IDLE;
    sendStatusUpdate();
  }

  switch (machineState) {
    case ConveyorState::IDLE:
      if (currentMode == Mode::AUTO && isObjectDetected()) {
        lastActivityMs = millis();
        softStart(config.autoSpeedPwm);
        machineState = ConveyorState::DETECT;
        sendStatusUpdate();
      }
      break;

    case ConveyorState::DETECT:
      if (!isObjectDetected()) {
        machineState = ConveyorState::IDLE;
        sendStatusUpdate();
        break;
      }
      machineState = ConveyorState::MEASURE;
      sendStatusUpdate();
      break;

    case ConveyorState::MEASURE:
      currentCategory = classifyObject();
      lastActivityMs = millis();
      machineState = ConveyorState::SORT;
      sendStatusUpdate();
      break;

    case ConveyorState::SORT:
      if (currentCategory == "S" || currentCategory == "Unknown") {
        machineState = ConveyorState::UPDATE_UI;
        break;
      }
      if (diverterPhase == DiverterPhase::IDLE) {
        if (currentCategory == "M") {
          startDiverter(DiverterType::LEFT);
        } else if (currentCategory == "L") {
          startDiverter(DiverterType::RIGHT);
        } else {
          machineState = ConveyorState::UPDATE_UI;
        }
      } else if (stepDiverter()) {
        machineState = ConveyorState::UPDATE_UI;
      }
      break;

    case ConveyorState::UPDATE_UI:
      persistCounters();
      sendStatusUpdate();
      machineState = ConveyorState::IDLE;
      break;

    case ConveyorState::CALIBRATING:
      if (millis() - calibrationStartMs >= CALIBRATION_MAX_MS) {
        endCalibration();
      }
      break;

    case ConveyorState::ERROR:
      stopConveyor();
      break;
  }
}

String htmlPage() {
  return R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8" />
<title>Sorting Conveyor</title>
<style>
body { font-family: Arial, sans-serif; background:#111; color:#eee; margin:0; padding:20px;}
button { padding:10px 20px; margin:5px; }
input { margin:4px 0; width:100%; }
.card { background:#222; padding:20px; border-radius:8px; display:inline-block; margin:10px; vertical-align:top; min-width:240px; }
.card.disabled { opacity:0.35; pointer-events:none; }
.status { font-size:1.4em; }
label { display:block; margin-top:8px; }
</style>
</head>
<body>
<h1>Sorting Conveyor SCADA</h1>
<div class="card">
  <div class="status">State: <span id="state">IDLE</span></div>
  <div class="status">Mode: <span id="mode">AUTO</span></div>
  <div class="status">Category: <span id="category">Unknown</span></div>
  <div class="status">PWM: <span id="speed-current">0</span> / <span id="speed-target">0</span> (<span id="speed-direction">forward</span>)</div>
</div>
<div class="card">
  <h2>Counters</h2>
  <p>S: <span id="count-s">0</span></p>
  <p>M: <span id="count-m">0</span></p>
  <p>L: <span id="count-l">0</span></p>
  <p>Unknown: <span id="count-u">0</span></p>
</div>
<div class="card">
  <button onclick="sendCmd('start')" id="btn-start">Start</button>
  <button onclick="sendCmd('stop')">Stop</button>
  <button onclick="sendCmd('mode')">Toggle Mode</button>
  <button onclick="sendCmd('calibrate')">Calibrate</button>
  <button onclick="sendCmd('resetCounters')">Reset Counters</button>
</div>
<div class="card" id="manual-card">
  <h2>Manual Control</h2>
  <p>Status: <span id="manual-status">Stopped</span></p>
  <p>Direction: <span id="manual-direction">Forward</span></p>
  <label>Manual speed: <span id="manual-speed-val">0</span></label>
  <input type="range" id="manual-speed-control" min="0" max="1023" oninput="updateManualSlider(this.value)" onchange="sendManualSpeed(this.value)">
  <div>
    <button onclick="manualRun(true)">Run</button>
    <button onclick="manualRun(false)">Stop</button>
    <button onclick="toggleManualDirection()">Toggle Direction</button>
  </div>
  <div>
    <button onclick="pushDiverter('left')">Push Left</button>
    <button onclick="pushDiverter('right')">Push Right</button>
  </div>
</div>
<div class="card">
  <h2>System Config</h2>
  <label>Auto speed: <span id="auto-speed-val">0</span></label>
  <input type="range" id="auto-speed" min="0" max="1023" oninput="updateSpeedLabel(this.value)">
  <label>Presence threshold</label>
  <input type="number" id="presence-threshold" min="0" max="1023">
  <label>Laser threshold</label>
  <input type="number" id="laser-threshold" min="0" max="1023">
  <label>Sensor height (mm)</label>
  <input type="number" id="sensor-height" min="0" max="2000">
  <label>Sensor spacing (mm)</label>
  <input type="number" id="sensor-spacing" min="0" max="2000">
  <button onclick="saveConfig()">Save Config</button>
</div>
<script>
let ws;
let latestConfig = {};
let latestManual = { running: false, reverse: false, targetPwm: 0 };
let manualInitialized = false;

function updateConfigUI(cfg) {
  document.getElementById('auto-speed').value = cfg.autoSpeedPwm;
  updateSpeedLabel(cfg.autoSpeedPwm);
  if (!manualInitialized) {
    document.getElementById('manual-speed-control').value = cfg.manualSpeedPwm;
    updateManualSlider(cfg.manualSpeedPwm);
  }
  document.getElementById('presence-threshold').value = cfg.presenceThreshold;
  document.getElementById('laser-threshold').value = cfg.laserThreshold;
  document.getElementById('sensor-height').value = cfg.sensorHeightMm;
  document.getElementById('sensor-spacing').value = cfg.sensorSpacingMm;
}

function updateSpeedLabel(value) {
  document.getElementById('auto-speed-val').textContent = value;
}

function updateManualSlider(value) {
  document.getElementById('manual-speed-val').textContent = value;
}

function saveConfig() {
  const payload = {
    autoSpeedPwm: parseInt(document.getElementById('auto-speed').value, 10),
    manualSpeedPwm: parseInt(document.getElementById('manual-speed-control').value, 10),
    presenceThreshold: parseInt(document.getElementById('presence-threshold').value, 10),
    laserThreshold: parseInt(document.getElementById('laser-threshold').value, 10),
    sensorHeightMm: parseInt(document.getElementById('sensor-height').value, 10),
    sensorSpacingMm: parseInt(document.getElementById('sensor-spacing').value, 10)
  };
  fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  });
}

function sendManualSpeed(value, persist = false) {
  fetch('/api/manual/speed', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ pwm: parseInt(value, 10), persist })
  });
}

function manualRun(run) {
  fetch('/api/manual/control', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ run })
  });
}

function toggleManualDirection() {
  const nextReverse = !latestManual.reverse;
  fetch('/api/manual/control', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ reverse: nextReverse })
  });
}

function pushDiverter(side) {
  fetch('/api/manual/diverter', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ side })
  });
}

function sendCmd(cmd) {
  fetch(`/api/${cmd}`, { method: 'POST' });
}

function connectWs() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = evt => {
    const data = JSON.parse(evt.data);
    document.getElementById('state').textContent = data.state;
    document.getElementById('mode').textContent = data.mode;
    document.getElementById('category').textContent = data.category;
    document.getElementById('count-s').textContent = data.counters.S;
    document.getElementById('count-m').textContent = data.counters.M;
    document.getElementById('count-l').textContent = data.counters.L;
    document.getElementById('count-u').textContent = data.counters.Unknown;
    const manualRunning = data.manual ? data.manual.running : false;
    document.getElementById('btn-start').disabled = data.mode === 'MANUAL' ? manualRunning : data.running;
    document.getElementById('speed-current').textContent = data.speed.current;
    document.getElementById('speed-target').textContent = data.speed.target;
    document.getElementById('speed-direction').textContent = data.speed.direction;

    const manualCard = document.getElementById('manual-card');
    if (manualCard) {
      manualCard.classList.toggle('disabled', data.mode !== 'MANUAL');
    }

    if (data.manual) {
      latestManual = data.manual;
      manualInitialized = true;
      document.getElementById('manual-status').textContent = data.manual.running ? 'Running' : 'Stopped';
      document.getElementById('manual-direction').textContent = data.manual.reverse ? 'Reverse' : 'Forward';
      document.getElementById('manual-speed-control').value = data.manual.targetPwm;
      updateManualSlider(data.manual.targetPwm);
    }
  };
  ws.onclose = () => setTimeout(connectWs, 2000);
}

connectWs();
fetch('/api/config').then(r => r.json()).then(cfg => updateConfigUI(cfg));
</script>
</body>
</html>
)rawliteral";
}

void onWebSocketEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *, uint8_t *, size_t) {
  if (type == WS_EVT_CONNECT) {
    sendStatusUpdate();
  }
}

void configureWebServer() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "text/html", htmlPage());
  });

  server.on("/api/config", HTTP_GET, [](AsyncWebServerRequest *request) {
    StaticJsonDocument<256> doc;
    doc["autoSpeedPwm"] = config.autoSpeedPwm;
    doc["manualSpeedPwm"] = config.manualSpeedPwm;
    doc["presenceThreshold"] = config.presenceThreshold;
    doc["laserThreshold"] = config.laserThreshold;
    doc["sensorHeightMm"] = config.sensorHeightMm;
    doc["sensorSpacingMm"] = config.sensorSpacingMm;
    String payload;
    serializeJson(doc, payload);
    request->send(200, "application/json", payload);
  });

  AsyncCallbackJsonWebHandler *configHandler = new AsyncCallbackJsonWebHandler("/api/config", [](AsyncWebServerRequest *request, JsonVariant &json) {
    JsonObjectConst obj = json.as<JsonObjectConst>();
    bool changed = false;

    if (obj.containsKey("autoSpeedPwm")) {
      config.autoSpeedPwm = clampPwm(obj["autoSpeedPwm"].as<uint16_t>());
      changed = true;
    }
    if (obj.containsKey("manualSpeedPwm")) {
      config.manualSpeedPwm = clampPwm(obj["manualSpeedPwm"].as<uint16_t>());
      manualTargetPwm = config.manualSpeedPwm;
      changed = true;
    }
    if (obj.containsKey("presenceThreshold")) {
      config.presenceThreshold = obj["presenceThreshold"].as<uint16_t>();
      changed = true;
    }
    if (obj.containsKey("laserThreshold")) {
      config.laserThreshold = obj["laserThreshold"].as<uint16_t>();
      changed = true;
    }
    if (obj.containsKey("sensorHeightMm")) {
      config.sensorHeightMm = obj["sensorHeightMm"].as<uint16_t>();
      changed = true;
    }
    if (obj.containsKey("sensorSpacingMm")) {
      config.sensorSpacingMm = obj["sensorSpacingMm"].as<uint16_t>();
      changed = true;
    }

    if (changed) {
      persistConfig();
      applyConfigSpeed();
      sendStatusUpdate();
    }

    request->send(200, "application/json", "{\"ok\":true}");
  });
  server.addHandler(configHandler);

  AsyncCallbackJsonWebHandler *manualSpeedHandler = new AsyncCallbackJsonWebHandler("/api/manual/speed", [](AsyncWebServerRequest *request, JsonVariant &json) {
    if (currentMode != Mode::MANUAL) {
      request->send(409, "application/json", "{\"error\":\"Manual mode required\"}");
      return;
    }
    JsonObjectConst obj = json.as<JsonObjectConst>();
    if (!obj.containsKey("pwm")) {
      request->send(400, "application/json", "{\"error\":\"Missing pwm\"}");
      return;
    }
    manualTargetPwm = clampPwm(obj["pwm"].as<uint16_t>());
    if (obj.containsKey("persist") && obj["persist"].as<bool>()) {
      config.manualSpeedPwm = manualTargetPwm;
      persistConfig();
    }
    if (manualRunning) {
      setConveyorSpeed(manualTargetPwm, !manualReverse);
    }
    sendStatusUpdate();
    request->send(200, "application/json", "{\"ok\":true}");
  });
  server.addHandler(manualSpeedHandler);

  AsyncCallbackJsonWebHandler *manualControlHandler = new AsyncCallbackJsonWebHandler("/api/manual/control", [](AsyncWebServerRequest *request, JsonVariant &json) {
    if (currentMode != Mode::MANUAL) {
      request->send(409, "application/json", "{\"error\":\"Manual mode required\"}");
      return;
    }
    JsonObjectConst obj = json.as<JsonObjectConst>();
    bool wantRun = manualRunning;
    bool wantReverse = manualReverse;
    if (obj.containsKey("run")) {
      wantRun = obj["run"].as<bool>();
    }
    if (obj.containsKey("reverse")) {
      wantReverse = obj["reverse"].as<bool>();
    }

    bool wasRunning = conveyorRunning;
    bool directionChanged = (wantReverse != manualReverse) && wasRunning;

    manualRunning = wantRun;
    manualReverse = wantReverse;

    if (directionChanged) {
      stopConveyor();
      delay(150);
    }

    if (manualRunning) {
      if (!conveyorRunning) {
        softStart(manualTargetPwm, !manualReverse);
      } else {
        setConveyorSpeed(manualTargetPwm, !manualReverse);
      }
    } else if (wasRunning) {
      stopConveyor();
    }

    sendStatusUpdate();
    request->send(200, "application/json", "{\"ok\":true}");
  });
  server.addHandler(manualControlHandler);

  AsyncCallbackJsonWebHandler *manualDiverterHandler = new AsyncCallbackJsonWebHandler("/api/manual/diverter", [](AsyncWebServerRequest *request, JsonVariant &json) {
    if (currentMode != Mode::MANUAL) {
      request->send(409, "application/json", "{\"error\":\"Manual mode required\"}");
      return;
    }
    JsonObjectConst obj = json.as<JsonObjectConst>();
    String side = obj.containsKey("side") ? obj["side"].as<String>() : String();
    if (side == "left") {
      startDiverter(DiverterType::LEFT);
    } else if (side == "right") {
      startDiverter(DiverterType::RIGHT);
    } else {
      request->send(400, "application/json", "{\"error\":\"Invalid side\"}");
      return;
    }
    sendStatusUpdate();
    request->send(200, "application/json", "{\"ok\":true}");
  });
  server.addHandler(manualDiverterHandler);

  server.on("/api/start", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (machineState == ConveyorState::ERROR) {
      request->send(409, "application/json", "{\"error\":\"ERROR state\"}");
      return;
    }
    if (currentMode == Mode::MANUAL) {
      manualRunning = true;
      if (!conveyorRunning) {
        softStart(manualTargetPwm, !manualReverse);
      } else {
        setConveyorSpeed(manualTargetPwm, !manualReverse);
      }
      sendStatusUpdate();
      request->send(200, "application/json", "{\"ok\":true}");
      return;
    }
    uint16_t startSpeed = config.autoSpeedPwm;
    if (!conveyorRunning) {
      softStart(startSpeed);
    } else {
      setConveyorSpeed(startSpeed, true);
    }
    machineState = ConveyorState::DETECT;
    sendStatusUpdate();
    request->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/stop", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (currentMode == Mode::MANUAL) {
      manualRunning = false;
    }
    stopConveyor();
    machineState = ConveyorState::IDLE;
    sendStatusUpdate();
    request->send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/api/mode", HTTP_POST, [](AsyncWebServerRequest *request) {
    currentMode = currentMode == Mode::AUTO ? Mode::MANUAL : Mode::AUTO;
    manualRunning = false;
    manualReverse = false;
    manualTargetPwm = config.manualSpeedPwm;
    stopConveyor();
    machineState = ConveyorState::IDLE;
    sendStatusUpdate();
    request->send(200, "application/json", "{\"ok\":true}");
  });

  server.onNotFound([](AsyncWebServerRequest *request) {
    request->send(404, "application/json", "{\"error\":\"Not found\"}");
  });

  ws.onEvent(onWebSocketEvent);
  server.addHandler(&ws);
  server.begin();
}

void setup() {
  Serial.begin(115200);
  EEPROM.begin(EEPROM_SIZE);
  loadCounters();
  loadConfig();

  pinMode(PIN_MOTOR_A_IN1, OUTPUT);
  pinMode(PIN_MOTOR_A_IN2, OUTPUT);
  pinMode(PIN_MOTOR_B_IN1, OUTPUT);
  pinMode(PIN_MOTOR_B_IN2, OUTPUT);
  pinMode(PIN_FRONT_PWM, OUTPUT);
  pinMode(PIN_REAR_PWM, OUTPUT);

  initServos();
  stopConveyor();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected: ");
  Serial.println(WiFi.localIP());

  configureWebServer();
  sendStatusUpdate();
}

void loop() {
  handleStateMachine();
  ws.cleanupClients();

  if (machineState == ConveyorState::ERROR && WiFi.status() != WL_CONNECTED) {
    machineState = ConveyorState::IDLE;
    stopConveyor();
    sendStatusUpdate();
  }
}