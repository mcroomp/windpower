#pragma once

#include <ArduinoJson.h>
#include <ctype.h>
#include <string>

#include "hx711_input.h"

constexpr size_t maxConfigBodyBytes = 2048;
constexpr size_t configJsonCapacity = 4096;

struct RuntimeConfig {
    AcquisitionConfig acquisition;
    std::string csvDestination;
    std::string ntpServer = "pool.ntp.org";

    bool operator==(const RuntimeConfig &other) const {
        return acquisition == other.acquisition && csvDestination == other.csvDestination &&
            ntpServer == other.ntpServer;
    }
};

inline bool knownKeys(JsonObjectConst object, std::initializer_list<const char *> allowed) {
    for (JsonPairConst pair : object) {
        bool known = false;
        for (const char *key : allowed) {
            known = known || pair.key() == key;
        }
        if (!known) {
            return false;
        }
    }
    return true;
}

inline bool validNtpServer(const std::string &name) {
    if (name.empty() || name.size() > 253 || name.front() == '.' || name.back() == '.') {
        return false;
    }
    size_t labelLength = 0;
    char previous = '.';
    for (unsigned char c : name) {
        if (c == '.') {
            if (labelLength == 0 || previous == '-') {
                return false;
            }
            labelLength = 0;
        } else {
            if (!(isalnum(c) || c == '-') || (labelLength == 0 && c == '-') ||
                    ++labelLength > 63) {
                return false;
            }
        }
        previous = c;
    }
    return previous != '-';
}

inline bool validCsvDestination(const std::string &url) {
    if (url.empty()) {
        return true;
    }
    if (url.size() > 512 || url.compare(0, 7, "http://") != 0 || url.size() <= 7) {
        return false;
    }
    const size_t hostEnd = url.find_first_of("/?", 7);
    const std::string authority = url.substr(7, hostEnd == std::string::npos ?
        std::string::npos : hostEnd - 7);
    const size_t portStart = authority.find(':');
    if (!validNtpServer(authority.substr(0, portStart))) {
        return false;
    }
    if (portStart != std::string::npos) {
        const std::string port = authority.substr(portStart + 1);
        if (port.empty() || port.size() > 5) {
            return false;
        }
        uint32_t number = 0;
        for (char c : port) {
            if (c < '0' || c > '9') {
                return false;
            }
            number = number * 10 + c - '0';
        }
        if (number == 0 || number > 65535) {
            return false;
        }
    }
    for (unsigned char c : url) {
        if (c <= 32 || c >= 127 || c == '#' || c == '\'' || c == '"' ||
                c == '<' || c == '>' || c == '\\' || c == '@') {
            return false;
        }
    }
    return true;
}

inline bool readConfigString(JsonVariantConst value, std::string &result) {
    if (!value.is<const char *>()) {
        return false;
    }
    const JsonString text = value.as<JsonString>();
    result.assign(text.c_str(), text.size());
    return result.find('\0') == std::string::npos;
}

inline bool configInterval(JsonVariantConst value, uint32_t minimum, uint32_t &result) {
    if (!value.is<uint32_t>()) {
        return false;
    }
    result = value.as<uint32_t>();
    return result >= minimum && result <= 60000;
}

inline bool applyConfigPatch(
    const RuntimeConfig &current, JsonVariantConst patch, RuntimeConfig &result,
    std::string &error
) {
    RuntimeConfig next = current;
    const auto fail = [&](const char *message) {
        error = message;
        return false;
    };
    if (!patch.is<JsonObjectConst>() ||
            !knownKeys(patch.as<JsonObjectConst>(),
                {"sample_interval_ms", "amplifiers", "csv", "time"})) {
        return fail("Expected a config object with only sample_interval_ms, amplifiers, csv, time.");
    }
    const JsonObjectConst object = patch.as<JsonObjectConst>();
    if (object.containsKey("sample_interval_ms") &&
            !configInterval(object["sample_interval_ms"], 10, next.acquisition.sampleIntervalMs)) {
        return fail("sample_interval_ms must be an integer in 10..60000.");
    }
    if (object.containsKey("amplifiers")) {
        if (!object["amplifiers"].is<JsonObjectConst>() ||
                !knownKeys(object["amplifiers"].as<JsonObjectConst>(), {"A", "B"})) {
            return fail("amplifiers must be an object containing only A and B.");
        }
        const JsonObjectConst amplifiers = object["amplifiers"];
        for (unsigned i = 0; i < 2; ++i) {
            const char *name = i == 0 ? "A" : "B";
            if (!amplifiers.containsKey(name)) {
                continue;
            }
            if (!amplifiers[name].is<JsonObjectConst>() ||
                    !knownKeys(amplifiers[name].as<JsonObjectConst>(), {"inputs", "settle_ms"})) {
                return fail("Each amplifier must contain only inputs and settle_ms.");
            }
            const JsonObjectConst amplifier = amplifiers[name];
            AmplifierConfig &settings = next.acquisition.amplifiers[i];
            if (amplifier.containsKey("settle_ms")) {
                if (!amplifier["settle_ms"].is<uint32_t>()) {
                    return fail("settle_ms must be an integer in 0..4294967295.");
                }
                settings.settleMs = amplifier["settle_ms"].as<uint32_t>();
            }
            if (!amplifier.containsKey("inputs")) {
                continue;
            }
            if (!amplifier["inputs"].is<JsonArrayConst>() ||
                    amplifier["inputs"].size() > 2) {
                return fail("inputs must be an array of at most two distinct channels; [] disables.");
            }
            settings.inputCount = 0;
            for (JsonVariantConst entry : amplifier["inputs"].as<JsonArrayConst>()) {
                if (!entry.is<JsonObjectConst>() ||
                        !knownKeys(entry.as<JsonObjectConst>(), {"channel", "gain"}) ||
                        entry.size() != 2 || !entry["channel"].is<const char *>() ||
                        !entry["gain"].is<uint8_t>()) {
                    return fail("Each input needs exactly channel (A/B) and integer gain.");
                }
                const JsonString channel = entry["channel"].as<JsonString>();
                const uint8_t gain = entry["gain"].as<uint8_t>();
                if (channel.size() != 1 ||
                        !((channel.c_str()[0] == 'A' && (gain == 64 || gain == 128)) ||
                          (channel.c_str()[0] == 'B' && gain == 32))) {
                    return fail("HX711 channel A supports gain 64/128; channel B supports only 32.");
                }
                if (settings.inputCount != 0 &&
                        settings.inputs[0].channel == channel.c_str()[0]) {
                    return fail("An amplifier cannot list the same channel twice.");
                }
                InputConfig &input = settings.inputs[settings.inputCount++];
                input.channel = channel.c_str()[0];
                input.gain = gain;
            }
        }
    }
    if (object.containsKey("csv")) {
        if (!object["csv"].is<JsonObjectConst>() ||
                !knownKeys(object["csv"].as<JsonObjectConst>(), {"destination"})) {
            return fail("csv must be an object containing only destination.");
        }
        const JsonObjectConst csv = object["csv"];
        if (csv.containsKey("destination") &&
                (!readConfigString(csv["destination"], next.csvDestination) ||
                 !validCsvDestination(next.csvDestination))) {
            return fail("csv.destination must be empty or a plain HTTP URL (max 512 characters).");
        }
    }
    if (object.containsKey("time")) {
        if (!object["time"].is<JsonObjectConst>() ||
                !knownKeys(object["time"].as<JsonObjectConst>(), {"ntp_server"})) {
            return fail("time must be an object containing only ntp_server.");
        }
        const JsonObjectConst time = object["time"];
        if (time.containsKey("ntp_server") &&
                (!readConfigString(time["ntp_server"], next.ntpServer) ||
                 !validNtpServer(next.ntpServer))) {
            return fail("time.ntp_server must be a hostname or IPv4 address (max 253 characters).");
        }
    }
    result = next;
    error.clear();
    return true;
}

inline bool parseConfigPatch(
    const RuntimeConfig &current, const std::string &body, RuntimeConfig &result,
    std::string &error
) {
    if (body.size() > maxConfigBodyBytes) {
        error = "Config body exceeds 2048 bytes.";
        return false;
    }
    struct Reader {
        const std::string &body;
        size_t position = 0;
        explicit Reader(const std::string &text) : body(text) {}
        int read() {
            return position < body.size() ? static_cast<unsigned char>(body[position++]) : -1;
        }
        size_t readBytes(char *buffer, size_t length) {
            size_t count = 0;
            while (count < length && position < body.size()) {
                buffer[count++] = body[position++];
            }
            return count;
        }
    } reader(body);
    DynamicJsonDocument document(configJsonCapacity);
    const DeserializationError status = deserializeJson(document, reader);
    if (status) {
        error = std::string("Invalid config JSON: ") + status.c_str();
        return false;
    }
    while (reader.position < body.size()) {
        const char c = body[reader.position++];
        if (c != ' ' && c != '\r' && c != '\n' && c != '\t') {
            error = "Unexpected data after config JSON.";
            return false;
        }
    }
    return applyConfigPatch(current, document.as<JsonVariantConst>(), result, error);
}

inline void writeAcquisitionConfig(JsonObject object, const AcquisitionConfig &settings) {
    object["sample_interval_ms"] = settings.sampleIntervalMs;
    JsonObject amplifiers = object.createNestedObject("amplifiers");
    for (unsigned i = 0; i < 2; ++i) {
        JsonObject amplifier = amplifiers.createNestedObject(i == 0 ? "A" : "B");
        const AmplifierConfig &config = settings.amplifiers[i];
        amplifier["settle_ms"] = config.settleMs;
        JsonArray inputs = amplifier.createNestedArray("inputs");
        for (unsigned j = 0; j < config.inputCount; ++j) {
            JsonObject input = inputs.createNestedObject();
            input["channel"] = config.inputs[j].channel == 'A' ? "A" : "B";
            input["gain"] = config.inputs[j].gain;
        }
    }
}

inline void writeRuntimeConfig(JsonObject object, const RuntimeConfig &settings) {
    writeAcquisitionConfig(object, settings.acquisition);
    object["csv"]["destination"] = settings.csvDestination;
    object["time"]["ntp_server"] = settings.ntpServer;
}
