#include <Arduino.h>
#include <ArduinoJson.h>
#include <Entropy.h>
#include <cmath>
#include <cstring>

namespace {
constexpr size_t FrameLimit = 2048;
char frame[FrameLimit];
size_t used = 0;
bool oversized = false, invalidByte = false;
bool reportedOversize = false;
uint32_t lastOversize = 0;
char boot[17], device[24], session[33];
uint32_t watermark = 0, heartbeat = 0, lastStatus = 0, sample = 0;
bool timeout = false;
String lastRequest, lastReply;

bool hexId(const char* value, size_t length) {
  return value && strlen(value) == length &&
      strspn(value, "0123456789abcdef") == length;
}

bool send(const String& line) {
  if (!Serial || Serial.availableForWrite() < static_cast<int>(line.length() + 1))
    return false;
  Serial.write(line.c_str(), line.length());
  Serial.write('\n');
  return true;
}

String encode(const JsonDocument& document) {
  String line;
  serializeJson(document, line);
  return line;
}

void envelope(JsonDocument& out, const char* type, const char* id) {
  out["v"] = 1;
  out["type"] = type;
  out["session"] = id;
  out["boot"] = boot;
}

void axis(JsonObject axis, const char* position, const char* velocity) {
  axis[position] = nullptr;
  axis[velocity] = nullptr;
  axis["feedback"] = "unknown";
  axis["reference"] = "unreferenced";
  axis["limit_min"] = nullptr;
  axis["limit_max"] = nullptr;
}

void status() {
  JsonDocument out;
  envelope(out, "status", session);
  out["sample"] = ++sample;
  out["uptime_ms"] = millis();
  auto data = out["data"].to<JsonObject>();
  data["source"] = "hardware";
  data["state"] = timeout ? "fault" : "unreferenced";
  data["mode"] = "manual";
  data["armed"] = false;
  data["arm_id"] = nullptr;
  data["profile_id"] = nullptr;
  data["motion_commissioned"] = false;
  axis(data["yaw"].to<JsonObject>(), "position_deg", "velocity_deg_s");
  axis(data["z"].to<JsonObject>(), "position_mm", "velocity_mm_s");
  data["grinder"]["command_on"] = false;
  data["grinder"]["feedback_on"] = nullptr;
  data["estop"] = "not_available";
  auto faults = data["faults"].to<JsonArray>();
  if (timeout) {
    auto fault = faults.add<JsonObject>();
    fault["code"] = "LINK_TIMEOUT";
    fault["message"] = "PC heartbeat expired.";
    fault["latched"] = true;
  }
  send(encode(out));
}

size_t memberCount(JsonVariantConst value) {
  size_t total = 0;
  if (value.is<JsonObjectConst>()) {
    for (auto pair : value.as<JsonObjectConst>()) total += 1 + memberCount(pair.value());
  } else if (value.is<JsonArrayConst>()) {
    for (auto child : value.as<JsonArrayConst>()) total += memberCount(child);
  }
  return total;
}

// Count lexical object separators and require exactly one complete JSON object.
bool framing(const char* line, size_t& members) {
  bool quoted = false, escaped = false, started = false;
  int depth = 0;
  for (const char* p = line; *p; ++p) {
    const char c = *p;
    if (quoted) {
      if (static_cast<unsigned char>(c) < 32) return false;
      if (escaped) {
        if (c == 'u' && strncmp(p, "u0000", 5) == 0) return false;
        escaped = false;
      }
      else if (c == '\\') escaped = true;
      else if (c == '"') quoted = false;
      continue;
    }
    if (strchr(" \t\r", c)) continue;
    if (!depth) {
      if (started || c != '{') return false;
      started = true;
    }
    if (c == '"' ) quoted = true;
    else if (c == '{' || c == '[') ++depth;
    else if (c == '}' || c == ']') --depth;
    else if (c == ':') ++members;
    else if (c == '\'') return false;
  }
  return started && !depth && !quoted;
}

bool knownFields(JsonObjectConst object, const char* const* keys, size_t count) {
  for (auto pair : object) {
    size_t i = 0;
    while (i < count && strcmp(pair.key().c_str(), keys[i])) ++i;
    if (i == count) return false;
  }
  return true;
}

bool finite(JsonVariantConst value) {
  return value.is<double>() && std::isfinite(value.as<double>());
}

// Decode once; validation and command execution remain in the main loop.
enum class Command { Hello, Ping, GetStatus, Stop, Disarm, StopAxis, Grinder, Arm, Jog, Unknown };

Command decodeCommand(const char* name) {
  struct Entry { const char* name; Command command; };
  static constexpr Entry commands[] = {
    {"HELLO", Command::Hello}, {"PING", Command::Ping},
    {"GET_STATUS", Command::GetStatus}, {"STOP", Command::Stop},
    {"DISARM", Command::Disarm}, {"STOP_AXIS", Command::StopAxis},
    {"GRINDER", Command::Grinder}, {"ARM", Command::Arm}, {"JOG", Command::Jog}
  };
  if (name)
    for (const auto& entry : commands)
      if (!strcmp(name, entry.name)) return entry.command;
  return Command::Unknown;
}

struct CommandResult {
  const char* error = nullptr;
  const char* message = nullptr;
  bool statusAfter = false;
  bool stopEvent = false;
};

void handleHello(JsonObjectConst data, const char* id, uint32_t seq,
                 JsonObject result, CommandResult& outcome) {
  if (data.size()!=3 || !data["client"].is<const char*>() ||
      !data["client_version"].is<const char*>() ||
      !data["protocol_minor"].is<int>() || data["protocol_minor"].as<int>() != 0) {
    outcome.error = "BAD_FIELD";
  } else {
    if (strcmp(session,id)) {
      strcpy(session,id);
      watermark = seq;
      lastRequest = "";
      lastReply = "";
      heartbeat = millis();
    }
    result["device"] = "TEENSY_4_1";
    result["device_id"] = device;
    result["firmware"] = "0.1.0-dev";
    result["protocol_minor"] = 0;
    auto capabilities = result["capabilities"].to<JsonArray>();
    for (auto capability : {"HELLO","PING","GET_STATUS","STOP","DISARM","STOP_AXIS","GRINDER_OFF"})
      capabilities.add(capability);
    result["motion_commissioned"] = false;
    result["profile_id"] = nullptr;
    result["armed"] = false;
    auto timing = result["timing_ms"].to<JsonObject>();
    timing["ping_period"] = 500;
    timing["link_timeout"] = 1500;
    timing["jog_refresh"] = 100;
    timing["jog_lease"] = 300;
    timing["status_period"] = 100;
  }
}

void handleStop(JsonObjectConst data, CommandResult& outcome) {
  const char* reason = data["reason"].as<const char*>();
  if (data.size() != 1 || !reason || strlen(reason) > 80)
    outcome.error = "BAD_FIELD";
  else
    outcome.stopEvent = true;
}

void handleStopAxis(JsonObjectConst data, JsonObject result, CommandResult& outcome) {
  const char* name = data["axis"] | "";
  if (data.size() != 1 || (strcmp(name, "yaw") && strcmp(name, "z")))
    outcome.error = "BAD_FIELD";
  else
    result["axis"] = name;
}

void handleMotion(Command command, JsonObjectConst data, CommandResult& outcome) {
  bool valid = false;
  switch (command) {
    case Command::Arm:
      valid = data.size() == 2 && data["profile_id"].is<const char*>() &&
              !strcmp(data["mode"] | "", "manual");
      break;
    case Command::Jog:
      valid = data.size() == 3 && hexId(data["arm_id"].as<const char*>(), 16) &&
              finite(data["yaw_deg_s"]) && finite(data["z_mm_s"]);
      break;
    case Command::Grinder:
      valid = data.size() == 2 && data["on"].is<bool>() &&
              hexId(data["arm_id"].as<const char*>(), 16);
      break;
    default:
      break;
  }
  outcome.error = valid ? "NOT_COMMISSIONED" : "BAD_FIELD";
  if (valid) outcome.message = "No approved motion profile is installed.";
}

// Only validated envelopes reach this dispatcher. No JSON work runs in an ISR.
CommandResult dispatchCommand(Command command, JsonObjectConst data,
                              const char* id, uint32_t seq, JsonObject result) {
  CommandResult outcome;
  switch (command) {
    case Command::Hello:
      handleHello(data, id, seq, result, outcome);
      break;
    case Command::Ping:
    case Command::GetStatus:
      if (data.size()) outcome.error = "BAD_FIELD";
      else if (command == Command::Ping) heartbeat = millis();
      else outcome.statusAfter = true;
      break;
    case Command::Stop:
      handleStop(data, outcome);
      break;
    case Command::Disarm:
      if (data.size()) outcome.error = "BAD_FIELD";
      else result["armed"] = false;
      break;
    case Command::StopAxis:
      handleStopAxis(data, result, outcome);
      break;
    case Command::Grinder:
      if (data["on"].is<bool>() && !data["on"].as<bool>()) {
        if (data.size() != 1) outcome.error = "BAD_FIELD";
        else result["command_on"] = false;
        break;
      }
      handleMotion(command, data, outcome);
      break;
    case Command::Arm:
    case Command::Jog:
      handleMotion(command, data, outcome);
      break;
    default:
      outcome.error = "NOT_SUPPORTED";
      break;
  }
  return outcome;
}

void process(const char* line, bool tooLong) {
  JsonDocument request, out;
  const char* error = nullptr;
  size_t members = 0;
  if (tooLong) error = "FRAME_TOO_LONG";
  else if (!framing(line, members) ||
           deserializeJson(request, line, DeserializationOption::NestingLimit(8)) ||
           members != memberCount(request.as<JsonVariantConst>())) error = "BAD_JSON";

  const char* cmd = request["cmd"].as<const char*>();
  const char* id = request["session"].as<const char*>();
  const char* requestedBoot = request["boot"].as<const char*>();
  uint32_t seq = request["seq"].as<uint32_t>();
  auto data = request["data"].as<JsonObjectConst>();
  const char* kind = request["type"] | "";
  const Command command = decodeCommand(cmd);
  const bool hello = command == Command::Hello;
  const bool grinderOff = command == Command::Grinder &&
      data["on"].is<bool>() && !data["on"].as<bool>();
  const bool removal = command == Command::Stop || command == Command::Disarm ||
      command == Command::StopAxis || grinderOff;
  const char* keys[] = {"v","type","session","boot","seq","cmd","data"};
  if (!error) {
    if (!request["v"].is<int>()) error = "BAD_FIELD";
    else if (request["v"].as<int>() != 1) error = "UNSUPPORTED_VERSION";
    else if (strcmp(kind,"request") || !hexId(id,32) || !request["seq"].is<uint32_t>() ||
             !seq || !cmd || !*cmd || data.isNull() ||
             !knownFields(request.as<JsonObjectConst>(), keys, 7) ||
             (hello && !request["boot"].isUnbound()) ||
             (!hello && (!removal || !request["boot"].isUnbound()) && !hexId(requestedBoot,16)))
      error = "BAD_FIELD";
  }

  bool cache = false, statusAfter = false, stopEvent = false;
  if (!error && !hello && !removal) {
    if (strcmp(session,id)) error = "SESSION_MISMATCH";
    else if (strcmp(boot,requestedBoot)) error = "BOOT_MISMATCH";
    else if (seq < watermark) error = "STALE_SEQ";
    else if (seq == watermark) {
      if (lastRequest == line) { send(lastReply); return; }
      error = "SEQ_REUSED";
    } else {
      watermark = seq;
      cache = true;
    }
  }

  auto result = out["data"].to<JsonObject>();
  CommandResult outcome;
  if (!error) {
    outcome = dispatchCommand(command, data, id, seq, result);
    error = outcome.error;
  }
  const char* message = outcome.message;
  statusAfter = outcome.statusAfter;
  stopEvent = outcome.stopEvent;

  const bool uncorrelated = tooLong || (error && !strcmp(error,"BAD_JSON"));
  envelope(out,error?"error":"ack", !uncorrelated && hexId(id,32)?id:nullptr);
  if (seq && !uncorrelated) out["seq"]=seq; else out["seq"]=nullptr;
  out["cmd"] = uncorrelated ? nullptr : cmd;
  out["state"] = error?"rejected":stopEvent?"accepted":"completed";
  if (error) {
    out.remove("data");
    out["code"]=error;
    out["message"]=message?message:error;
  }
  String response = encode(out);
  if (cache) { lastRequest = line; lastReply = response; }
  send(response);
  if (stopEvent) {
    out["type"]="event";
    out["event"]="command";
    out["state"]="completed";
    result["armed"]=false;
    result["detail"]="controller_stop_procedure_finished";
    send(encode(out));
  }
  if (statusAfter) status();
}

void receive() {
  for (int i=0; i<256 && Serial.available(); ++i) {
    const int byte = Serial.read();
    if (byte < 0) break;
    if (byte == '\n') {
      frame[used] = 0;
      if (oversized) {
        const uint32_t now = millis();
        if (!reportedOversize || now-lastOversize >= 100) {
          process("",true);
          reportedOversize = true;
          lastOversize = now;
        }
      } else if (invalidByte) process("",false);
      else if (strspn(frame," \t\r") != used) process(frame,false);
      invalidByte = false;
      used = 0;
      oversized = false;
    } else if (used == FrameLimit-1) {
      oversized = true;
    } else if (!oversized) {
      if (byte == 0) invalidByte = true;
      frame[used++] = static_cast<char>(byte);
    }
  }
}
}

void setup() {
  Entropy.Initialize();
  const uint32_t first = Entropy.random(), second = Entropy.random();
  snprintf(boot,sizeof(boot),"%08lx%08lx", static_cast<unsigned long>(first),
           static_cast<unsigned long>(second));
  snprintf(device,sizeof(device),"T41-%08lx%08lx",static_cast<unsigned long>(HW_OCOTP_MAC1),
           static_cast<unsigned long>(HW_OCOTP_MAC0));
}

void loop() {
  if (!Serial) {
    session[0] = 0;
    invalidByte = false;
    used = 0;
    oversized = false;
    return;
  }
  if (session[0] && millis()-heartbeat >= 1500) timeout = true;
  receive();
  const uint32_t now = millis();
  if (session[0] && now-lastStatus >= 100) {
    lastStatus = now;
    status();
  }
}

