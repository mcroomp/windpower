#pragma once

#include <stdint.h>

enum class Hx711ReadStatus { Ready, Settling, Timeout, Disabled };

struct InputConfig {
    char channel = 'A';
    uint8_t gain = 128;

    bool operator==(const InputConfig &other) const {
        return channel == other.channel && gain == other.gain;
    }
};

struct AmplifierConfig {
    uint32_t settleMs = 400;
    uint8_t inputCount = 1;
    InputConfig inputs[2];

    bool operator==(const AmplifierConfig &other) const {
        if (settleMs != other.settleMs || inputCount != other.inputCount) {
            return false;
        }
        for (unsigned i = 0; i < inputCount; ++i) {
            if (!(inputs[i] == other.inputs[i])) {
                return false;
            }
        }
        return true;
    }
};

struct AcquisitionConfig {
    uint32_t sampleIntervalMs = 100;
    AmplifierConfig amplifiers[2];

    bool operator==(const AcquisitionConfig &other) const {
        return sampleIntervalMs == other.sampleIntervalMs &&
            amplifiers[0] == other.amplifiers[0] && amplifiers[1] == other.amplifiers[1];
    }
};

struct InputReading {
    unsigned amplifier;
    char channel;
    uint8_t gain;
    int32_t raw;
};

inline const char *inputLabel(const InputReading &reading) {
    return reading.amplifier == 0 ? (reading.channel == 'A' ? "A1" : "A2") :
        (reading.channel == 'A' ? "B1" : "B2");
}

class Hx711Input {
public:
    template <class Adc, class Clock>
    Hx711ReadStatus read(
        Adc &adc, Clock clock, uint32_t timeoutMs, uint8_t desiredGain,
        uint32_t settleMs, int32_t &raw
    ) {
        if (desiredGain != selectedGain) {
            if (!adc.wait_ready_timeout(timeoutMs)) {
                return Hx711ReadStatus::Timeout;
            }
            adc.set_gain(desiredGain);
            // These trailing clock pulses select the NEXT conversion, not the value just read.
            adc.read();
            selectedGain = desiredGain;
            lastCheckedAt = clock();
            settledMs = 0;
            return Hx711ReadStatus::Settling;
        }
        const uint32_t now = clock();
        if (settledMs < settleMs) {
            settledMs += static_cast<uint32_t>(now - lastCheckedAt);
        }
        lastCheckedAt = now;
        if (settledMs < settleMs) {
            return Hx711ReadStatus::Settling;
        }
        if (!adc.wait_ready_timeout(timeoutMs)) {
            return Hx711ReadStatus::Timeout;
        }
        raw = static_cast<int32_t>(adc.read());
        return Hx711ReadStatus::Ready;
    }

    uint8_t gain() const { return selectedGain; }

private:
    uint8_t selectedGain = 0;
    uint32_t lastCheckedAt = 0;
    uint64_t settledMs = 0;
};

class AmplifierAcquisition {
public:
    void configure(const AmplifierConfig &requested) {
        if (!configured || !(settings == requested)) {
            settings = requested;
            input = Hx711Input{};
            nextInput = 0;
            hasSample = false;
            configured = true;
        }
    }

    template <class Adc, class Clock>
    Hx711ReadStatus read(
        Adc &adc, Clock clock, uint32_t timeoutMs, unsigned amplifier, InputReading &reading
    ) {
        if (settings.inputCount == 0) {
            return Hx711ReadStatus::Disabled;
        }
        const InputConfig &selected = settings.inputs[nextInput];
        int32_t raw;
        const auto status = input.read(
            adc, clock, timeoutMs, selected.gain, settings.settleMs, raw);
        if (status == Hx711ReadStatus::Ready) {
            reading = {amplifier, selected.channel, selected.gain, raw};
            hasSample = true;
            nextInput = (nextInput + 1) % settings.inputCount;
        }
        return status;
    }

    bool applied() const { return settings.inputCount == 0 || hasSample; }
    uint8_t selectedGain() const { return input.gain(); }

private:
    AmplifierConfig settings;
    Hx711Input input;
    uint8_t nextInput = 0;
    bool configured = false;
    bool hasSample = false;
};
