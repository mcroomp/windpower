#include <assert.h>
#include <stdlib.h>
#include <string>

#include "runtime_config.h"
#include "sample_csv.h"
#include "time_status.h"

namespace {
uint32_t now = 0;

struct Adc {
    uint8_t currentGain = 32;
    uint8_t nextGain = 32;
    bool ready = true;
    int reads = 0;

    bool wait_ready_timeout(uint32_t) {
        now += 10;
        return ready;
    }

    void set_gain(uint8_t gain) { nextGain = gain; }

    int32_t read() {
        ++reads;
        const int32_t value = currentGain == 128 ? -128 : currentGain;
        currentGain = nextGain;
        return value;
    }
};

uint32_t clockMs() { return now; }

AmplifierConfig alternatingConfig() {
    AmplifierConfig config;
    config.inputCount = 2;
    config.inputs[0].channel = 'A';
    config.inputs[0].gain = 64;
    config.inputs[1].channel = 'B';
    config.inputs[1].gain = 32;
    return config;
}

void switchingDiscardsPreviousChannelAndHonorsConfiguredSettling() {
    now = 0;
    Adc adc;
    Hx711Input input;
    int32_t raw = 999;
    assert(input.read(adc, clockMs, 100, 128, 400, raw) == Hx711ReadStatus::Settling);
    assert(raw == 999 && adc.reads == 1);
    now = 409;
    assert(input.read(adc, clockMs, 100, 128, 400, raw) == Hx711ReadStatus::Settling);
    now = 410;
    assert(input.read(adc, clockMs, 100, 128, 400, raw) == Hx711ReadStatus::Ready);
    assert(raw == -128);

    assert(input.read(adc, clockMs, 100, 32, 800, raw) == Hx711ReadStatus::Settling);
    assert(raw == -128);
    now += 799;
    assert(input.read(adc, clockMs, 100, 32, 800, raw) == Hx711ReadStatus::Settling);
    ++now;
    assert(input.read(adc, clockMs, 100, 32, 800, raw) == Hx711ReadStatus::Ready);
    assert(raw == 32);
}

void failedReadAndReplacementRequestNeverPublishWrongChannel() {
    now = UINT32_MAX - 100;
    Adc adc;
    Hx711Input input;
    int32_t raw = 999;
    adc.ready = false;
    assert(input.read(adc, clockMs, 100, 128, 400, raw) == Hx711ReadStatus::Timeout);
    assert(adc.reads == 0 && raw == 999);
    adc.ready = true;
    assert(input.read(adc, clockMs, 100, 128, 400, raw) == Hx711ReadStatus::Settling);
    now += 50;
    assert(input.read(adc, clockMs, 100, 32, 400, raw) == Hx711ReadStatus::Settling);
    now += 399;
    assert(input.read(adc, clockMs, 100, 32, 400, raw) == Hx711ReadStatus::Settling);
    ++now;
    assert(input.read(adc, clockMs, 100, 32, 400, raw) == Hx711ReadStatus::Ready);
    assert(raw == 32);
    adc.ready = false;
    assert(input.read(adc, clockMs, 100, 32, 400, raw) == Hx711ReadStatus::Timeout);
}

void settlingAllowsZeroAndLongDurationsAcrossTimerWrap() {
    now = 0;
    Adc adc;
    Hx711Input input;
    int32_t raw = 999;
    assert(input.read(adc, clockMs, 100, 64, 0, raw) == Hx711ReadStatus::Settling);
    assert(adc.reads == 1 && raw == 999);
    assert(input.read(adc, clockMs, 100, 64, 0, raw) == Hx711ReadStatus::Ready);
    assert(raw == 64);
    now = 0;
    assert(input.read(adc, clockMs, 100, 32, UINT32_MAX, raw) == Hx711ReadStatus::Settling);
    now = 8;
    assert(input.read(adc, clockMs, 100, 32, UINT32_MAX, raw) == Hx711ReadStatus::Settling);
    now = 20;
    assert(input.read(adc, clockMs, 100, 32, UINT32_MAX, raw) == Hx711ReadStatus::Ready);
    assert(raw == 32);
}

void amplifiersAlternateIndependentlyAndReconfigureSafely() {
    now = 0;
    Adc first, second;
    AmplifierAcquisition primary, secondary;
    AmplifierConfig config = alternatingConfig();
    primary.configure(config);
    secondary.configure(AmplifierConfig{});
    InputReading reading{};
    const auto poll = [&] { return primary.read(first, clockMs, 100, 0, reading); };
    assert(!primary.applied());
    assert(poll() == Hx711ReadStatus::Settling);
    assert(secondary.read(second, clockMs, 100, 1, reading) == Hx711ReadStatus::Settling);
    now += 400;
    assert(poll() == Hx711ReadStatus::Ready);
    const InputReading queued = reading;
    for (unsigned phase = 0; phase < 4; ++phase) {
        assert(reading.channel == (phase % 2 == 0 ? 'A' : 'B'));
        assert(reading.gain == (phase % 2 == 0 ? 64 : 32));
        assert(reading.raw == reading.gain);
        assert(primary.applied());
        assert(poll() == Hx711ReadStatus::Settling);
        assert(secondary.read(second, clockMs, 100, 1, reading) == Hx711ReadStatus::Ready);
        assert(reading.raw == -128 && reading.amplifier == 1);
        now += 400;
        first.ready = false;
        assert(poll() == Hx711ReadStatus::Timeout);
        first.ready = true;
        assert(poll() == Hx711ReadStatus::Ready);
    }
    assert(poll() == Hx711ReadStatus::Settling);
    config.inputCount = 1;
    config.inputs[0].gain = 128;
    primary.configure(config);
    assert(!primary.applied());
    assert(poll() == Hx711ReadStatus::Settling);
    now += 399;
    assert(poll() == Hx711ReadStatus::Settling);
    ++now;
    assert(poll() == Hx711ReadStatus::Ready);
    assert(reading.raw == -128 && reading.gain == 128 && reading.channel == 'A');
    assert(queued.channel == 'A' && queued.gain == 64 && queued.raw == 64);
    primary.configure(config);
    assert(primary.applied() && poll() == Hx711ReadStatus::Ready);
    config.settleMs = 700;
    primary.configure(config);
    assert(!primary.applied() && poll() == Hx711ReadStatus::Settling);
    now += 699;
    assert(poll() == Hx711ReadStatus::Settling);
    ++now;
    assert(poll() == Hx711ReadStatus::Ready);
    config.inputCount = 0;
    primary.configure(config);
    const int reads = first.reads;
    assert(primary.applied() && poll() == Hx711ReadStatus::Disabled);
    assert(first.reads == reads);
    config = alternatingConfig();
    config.inputs[0] = config.inputs[1];
    config.inputCount = 1;
    primary.configure(config);
    assert(poll() == Hx711ReadStatus::Settling);
    now += 400;
    assert(poll() == Hx711ReadStatus::Ready);
    assert(reading.channel == 'B' && std::string(inputLabel(reading)) == "A2");
}

void configPatchesAreStrictPartialAndTransactional() {
    RuntimeConfig current;
    current.csvDestination = "http://receiver.example:8999/v1/csv";
    RuntimeConfig next;
    std::string error;
    assert(parseConfigPatch(current, R"({
        "sample_interval_ms":10,
        "amplifiers":{
            "A":{"inputs":[{"channel":"B","gain":32},{"channel":"A","gain":128}],"settle_ms":60000},
            "B":{"inputs":[]}
        },
        "time":{"ntp_server":"192.168.1.1"}
    })", next, error));
    assert(next.acquisition.sampleIntervalMs == 10);
    assert(next.acquisition.amplifiers[0].settleMs == 60000);
    assert(next.acquisition.amplifiers[0].inputCount == 2);
    assert(next.acquisition.amplifiers[0].inputs[0].channel == 'B');
    assert(next.acquisition.amplifiers[1].inputCount == 0);
    assert(next.csvDestination == current.csvDestination && next.ntpServer == "192.168.1.1");
    current = next;
    assert(parseConfigPatch(current, R"({"amplifiers":{"A":{"settle_ms":400}}})", next, error));
    assert(next.acquisition.amplifiers[0].inputs[0].channel == 'B');
    assert(next.acquisition.amplifiers[0].settleMs == 400);
    assert(next.acquisition.amplifiers[1].inputCount == 0);
    assert(parseConfigPatch(current, R"({"csv":{"destination":""}})", next, error));
    assert(next.csvDestination.empty());
    assert(parseConfigPatch(current, "{} \n", next, error) && next == current);
    assert(parseConfigPatch(current,
        R"({"amplifiers":{"A":{"settle_ms":0},"B":{"settle_ms":4294967295}}})", next, error));
    assert(next.acquisition.amplifiers[0].settleMs == 0);
    assert(next.acquisition.amplifiers[1].settleMs == UINT32_MAX);
    assert(parseConfigPatch(current, R"({"amplifiers":{"A":{"settle_ms":60001}}})", next, error));
    assert(next.acquisition.amplifiers[0].settleMs == 60001);
    for (const char *invalid : {
        "", "null", "[]", "{", "{}{}", "{} rubbish", R"({"unknown":1})",
        R"({"sample_interval_ms":9})", R"({"sample_interval_ms":60001})",
        R"({"sample_interval_ms":-10})", R"({"sample_interval_ms":10.5})",
        R"({"sample_interval_ms":true})", R"({"sample_interval_ms":"100"})",
        R"({"amplifiers":null})", R"({"amplifiers":{"C":{}}})",
        R"({"amplifiers":{"A":null}})", R"({"amplifiers":{"A":{"settle_ms":-1}}})",
        R"({"amplifiers":{"A":{"settle_ms":4294967296}}})",
        R"({"amplifiers":{"A":{"settle_ms":18446744073709551616}}})",
        R"({"amplifiers":{"A":{"settle_ms":1e300}}})",
        R"({"amplifiers":{"A":{"settle_ms":"0"}}})",
        R"({"amplifiers":{"A":{"settle_ms":1.5}}})",
        R"({"amplifiers":{"A":{"settle_ms":true}}})",
        R"({"amplifiers":{"A":{"settle_ms":null}}})",
        R"({"amplifiers":{"A":{"inputs":null}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"A","gain":32}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"B","gain":64}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"a","gain":64}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"A\u0000","gain":64}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"A","gain":320}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"A","gain":true}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"A"}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"A","gain":64,"extra":1}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{"channel":"A","gain":64},{"channel":"A","gain":128}]}}})",
        R"({"amplifiers":{"A":{"inputs":[{},{},{}]}}})",
        R"({"csv":{"destination":"https://receiver.example/csv"}})",
        R"({"csv":{"destination":"http:///missing-host"}})",
        R"({"csv":{"destination":"http://:8999/csv"}})",
        R"({"csv":{"destination":"http://host:65536/csv"}})",
        R"({"csv":{"destination":"http://host:0/csv"}})",
        R"({"csv":{"destination":"http://host:/csv"}})",
        R"({"csv":{"destination":"http://host:wrong/csv"}})",
        R"({"csv":{"destination":"http://receiver.example/\u0000"}})",
        R"({"csv":{"destination":null}})", R"({"csv":{"typo":1}})",
        R"({"time":{"ntp_server":""}})", R"({"time":{"ntp_server":"bad name"}})",
        R"({"time":{"ntp_server":"-bad.example"}})", R"({"time":{"ntp_server":"bad..example"}})",
        R"({"time":{"ntp_server":null}})",
        R"({"sample_interval_ms":500,"time":{"ntp_server":false}})"
    }) {
        next = current;
        if (parseConfigPatch(current, invalid, next, error)) {
            fprintf(stderr, "Unexpected accepted config: %s\n", invalid);
            abort();
        }
        assert(!error.empty() && next == current);
    }
    assert(!parseConfigPatch(current, std::string(2049, ' '), next, error));
    assert(!validCsvDestination("http://receiver/" + std::string(512, 'x')));
    assert(!validNtpServer(std::string(64, 'x') + ".example"));
    current.acquisition.amplifiers[0].settleMs = 0;
    current.acquisition.amplifiers[1].settleMs = UINT32_MAX;
    DynamicJsonDocument document(configJsonCapacity);
    writeRuntimeConfig(document.to<JsonObject>(), current);
    assert(!document.overflowed());
    std::string saved;
    serializeJson(document, saved);
    RuntimeConfig restored;
    assert(parseConfigPatch(RuntimeConfig{}, saved, restored, error));
    assert(restored == current);
}

void timeStatusTracksSynchronizationAndMonotonicAge() {
    char status[224];
    int written = formatTimeStatusJson(123, 1234567, -1, status, sizeof(status));
    assert(written > 0 && static_cast<size_t>(written) < sizeof(status));
    assert(std::string(status) ==
        "{\"unix_time_us\":null,\"uptime_us\":1234567,"
        "\"ntp_synchronized\":false,\"last_sync_age_ms\":null}");
    written = formatTimeStatusJson(1796200000123456LL, 0, 0, status, sizeof(status));
    assert(written > 0 && static_cast<size_t>(written) < sizeof(status));
    assert(std::string(status) ==
        "{\"unix_time_us\":1796200000123456,\"uptime_us\":0,"
        "\"ntp_synchronized\":true,\"last_sync_age_ms\":0}");
    written = formatTimeStatusJson(
        1796200000000000LL, 5000001234567LL, 5000000000000LL, status, sizeof(status));
    assert(written > 0 && static_cast<size_t>(written) < sizeof(status));
    assert(std::string(status) ==
        "{\"unix_time_us\":1796200000000000,\"uptime_us\":5000001234567,"
        "\"ntp_synchronized\":true,\"last_sync_age_ms\":1234}");
    char tooSmall[8];
    assert(formatTimeStatusJson(0, 0, -1, tooSmall, sizeof(tooSmall)) >=
        static_cast<int>(sizeof(tooSmall)));
}

void csvPreservesSignedCountsAndPerSampleConfiguration() {
    Sample sample{{1735689600, 123456}, 0, 17, {0, 'A', 128, -8388608}};
    char row[128];
    const int written = formatSampleCsv(sample, 1, row, sizeof(row));
    assert(written > 0 && static_cast<size_t>(written) < sizeof(row));
    assert(std::string(row) == "1,00:00:00.123,1735689600123456,A1,-8388608,128\n");
    sample.reading = {1, 'A', 64, 8388607};
    assert(formatSampleCsv(sample, 2, row, sizeof(row)) > 0);
    assert(std::string(row) == "2,00:00:00.123,1735689600123456,B1,8388607,64\n");
    sample.reading = {0, 'B', 32, -42};
    assert(formatSampleCsv(sample, 3, row, sizeof(row)) > 0);
    assert(std::string(row) == "3,00:00:00.123,1735689600123456,A2,-42,32\n");
    sample.reading.amplifier = 1;
    assert(formatSampleCsv(sample, 4, row, sizeof(row)) > 0);
    assert(std::string(row) == "4,00:00:00.123,1735689600123456,B2,-42,32\n");
    char tooSmall[8];
    assert(formatSampleCsv(sample, 4, tooSmall, sizeof(tooSmall)) >=
        static_cast<int>(sizeof(tooSmall)));
}
}

int main() {
    setenv("TZ", "UTC", 1);
    tzset();
    switchingDiscardsPreviousChannelAndHonorsConfiguredSettling();
    failedReadAndReplacementRequestNeverPublishWrongChannel();
    settlingAllowsZeroAndLongDurationsAcrossTimerWrap();
    amplifiersAlternateIndependentlyAndReconfigureSafely();
    configPatchesAreStrictPartialAndTransactional();
    csvPreservesSignedCountsAndPerSampleConfiguration();
    timeStatusTracksSynchronizationAndMonotonicAge();
    puts("PASS: config validation, independent acquisition, settling, CSV, and time status tests.");
}
