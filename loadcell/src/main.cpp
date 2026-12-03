#include <Arduino.h>
#include <HTTPClient.h>
#include <HX711.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <atomic>
#include <esp_sntp.h>
#include <esp_timer.h>
#include <sys/time.h>
#include <time.h>

#include "config.h"
#include "ota.h"
#include "runtime_config.h"
#include "sample_csv.h"
#include "time_status.h"

namespace {
constexpr time_t earliestValidTime = 1577836800; // 2020-01-01 UTC
constexpr char firmwareVersion[] = "1.0.0";

struct ConfigRequest {
    AcquisitionConfig acquisition;
    uint32_t revision = 1;
};

struct AcquisitionStatus {
    ConfigRequest active;
    uint32_t appliedRevision = 0;
    Hx711ReadStatus states[2] = {Hx711ReadStatus::Settling, Hx711ReadStatus::Settling};
    uint8_t selectedGains[2] = {0, 0};
};

HX711 scales[2];
WebServer server(config::webPort);
Preferences preferences;
QueueHandle_t samples;
QueueHandle_t latestSamples[2];
QueueHandle_t configRequests;
QueueHandle_t acquisitionStatus;
RuntimeConfig settings;
uint32_t configRevision = 1;
std::atomic<uint32_t> droppedSamples{0};
std::atomic<uint32_t> hx711Timeouts{0};
String filename;
String batch;
size_t batchRows = 0;
uint32_t rowNumber = 0;
bool headerPending = true;
uint32_t lastPostAttempt = 0;
uint32_t uploadFailures = 0;
String lastUploadError;
portMUX_TYPE timeSyncMux = portMUX_INITIALIZER_UNLOCKED;
int64_t lastSyncUptimeUs = -1;
char ntpServer[254];

void onTimeSynchronized(timeval *) {
    const int64_t uptimeUs = esp_timer_get_time();
    portENTER_CRITICAL(&timeSyncMux);
    lastSyncUptimeUs = uptimeUs;
    portEXIT_CRITICAL(&timeSyncMux);
}

void configureNtp() {
    if (sntp_enabled()) {
        sntp_stop();
    }
    strcpy(ntpServer, settings.ntpServer.c_str());
    configTime(config::utcOffsetSeconds, 0, ntpServer);
}

[[noreturn]] void halt(const char *message) {
    Serial.println(message);
    for (;;) {
        delay(1000);
    }
}

void sendError(int status, const String &message) {
    Serial.println(message);
    StaticJsonDocument<512> document;
    document["error"] = message;
    String body;
    serializeJson(document, body);
    server.send(status, "application/json", body);
}

void sendJson(int status, const JsonDocument &document) {
    server.sendHeader("Cache-Control", "no-store");
    if (document.overflowed()) {
        sendError(500, "Cannot allocate complete JSON response.");
        return;
    }
    String body;
    serializeJson(document, body);
    server.send(status, "application/json", body);
}

bool uploadFailed(const String &message) {
    ++uploadFailures;
    lastUploadError = message;
    Serial.println(message);
    return false;
}

bool postCsv(const String &content) {
    if (WiFi.status() != WL_CONNECTED || settings.csvDestination.empty()) {
        return uploadFailed("CSV upload unavailable: check Wi-Fi and destination.");
    }
    HTTPClient http;
    const String destination(settings.csvDestination.c_str());
    const String url = destination +
        (destination.indexOf('?') >= 0 ? "&filename=" : "?filename=") + filename;
    http.setConnectTimeout(config::httpTimeoutMs);
    http.setTimeout(config::httpTimeoutMs);
    if (!http.begin(url)) {
        return uploadFailed("CSV upload failed: cannot initialize HTTP request.");
    }
    http.addHeader("Content-Type", "text/csv");
    const int status = http.POST(content);
    http.end();
    if (status < 200 || status >= 300) {
        return uploadFailed("CSV upload failed: HTTP status/error " + String(status) +
            "; retaining batch.");
    }
    lastUploadError = "";
    return true;
}

bool flushBatch(bool includePartial = true) {
    if (filename.isEmpty()) {
        return false;
    }
    if (headerPending) {
        if (!postCsv(sampleCsvHeader)) {
            return false;
        }
        headerPending = false;
    }
    if (batchRows > 0 && (includePartial || batchRows == config::batchSize)) {
        if (!postCsv(batch)) {
            return false;
        }
        batch = "";
        batchRows = 0;
    }
    return true;
}

void startFile(const timeval &timestamp) {
    tm localTime;
    localtime_r(&timestamp.tv_sec, &localTime);
    char name[96];
    snprintf(name, sizeof(name), "%04d%02d%02d_%02d%02d%02d_%03ld_tpdata.csv",
        localTime.tm_year + 1900, localTime.tm_mon + 1, localTime.tm_mday,
        localTime.tm_hour, localTime.tm_min, localTime.tm_sec,
        static_cast<long>(timestamp.tv_usec / 1000));
    filename = name;
    rowNumber = 0;
    headerPending = true;
    Serial.println("CSV file: " + filename);
}

void appendSample(const Sample &sample) {
    char row[128];
    const int written = formatSampleCsv(sample, rowNumber + 1, row, sizeof(row));
    if (written < 0 || static_cast<size_t>(written) >= sizeof(row)) {
        halt("Cannot format complete CSV sample.");
    }
    ++rowNumber;
    batch += row;
    ++batchRows;
}

void acquireSamples(void *) {
    AmplifierAcquisition amplifiers[2];
    AcquisitionStatus status;
    uint32_t lastWarning = millis() - 10000;
    for (;;) {
        const uint32_t started = millis();
        ConfigRequest request;
        if (xQueueReceive(configRequests, &request, 0) == pdTRUE) {
            status.active = request;
            for (unsigned i = 0; i < 2; ++i) {
                amplifiers[i].configure(request.acquisition.amplifiers[i]);
            }
        }
        for (unsigned i = 0; i < 2; ++i) {
            Sample sample{};
            status.states[i] = amplifiers[i].read(
                scales[i], millis, config::hx711TimeoutMs, i, sample.reading);
            status.selectedGains[i] = amplifiers[i].selectedGain();
            if (status.states[i] == Hx711ReadStatus::Timeout) {
                ++hx711Timeouts;
                if (millis() - lastWarning >= 10000) {
                    Serial.println("HX711 timeout; affected amplifier reading not emitted.");
                    lastWarning = millis();
                }
            } else if (status.states[i] == Hx711ReadStatus::Ready) {
                gettimeofday(&sample.timestamp, nullptr);
                sample.uptimeMs = millis();
                sample.configRevision = status.active.revision;
                xQueueOverwrite(latestSamples[i], &sample);
                if (sample.timestamp.tv_sec < earliestValidTime) {
                    if (millis() - lastWarning >= 10000) {
                        Serial.println("Waiting for NTP time; no timestamped rows emitted.");
                        lastWarning = millis();
                    }
                } else if (xQueueSend(samples, &sample, 0) != pdTRUE) {
                    ++droppedSamples;
                    if (millis() - lastWarning >= 10000) {
                        Serial.println("CSV sample queue full; dropping new samples.");
                        lastWarning = millis();
                    }
                }
            }
        }
        if (amplifiers[0].applied() && amplifiers[1].applied()) {
            status.appliedRevision = status.active.revision;
        }
        xQueueOverwrite(acquisitionStatus, &status);
        const uint32_t elapsed = millis() - started;
        const uint32_t interval = status.active.acquisition.sampleIntervalMs;
        // A config request wakes this wait even when the previous interval was long.
        const TickType_t waitTicks = pdMS_TO_TICKS(elapsed < interval ? interval - elapsed : 1);
        xQueuePeek(configRequests, &request, waitTicks > 0 ? waitTicks : 1);
    }
}

void writeSampleStatus(JsonObject object, const Sample &sample) {
    object["config_revision"] = sample.configRevision;
    object["age_ms"] = static_cast<uint32_t>(millis() - sample.uptimeMs);
    object["clock_valid"] = sample.timestamp.tv_sec >= earliestValidTime;
    object["input"] = inputLabel(sample.reading);
    object["channel"] = sample.reading.channel == 'A' ? "A" : "B";
    object["raw"] = sample.reading.raw;
    object["gain"] = sample.reading.gain;
}

const char *stateName(Hx711ReadStatus state) {
    switch (state) {
    case Hx711ReadStatus::Ready: return "ready";
    case Hx711ReadStatus::Settling: return "settling";
    case Hx711ReadStatus::Timeout: return "timeout";
    case Hx711ReadStatus::Disabled: return "disabled";
    }
    return "unknown";
}

void serveStatus() {
    DynamicJsonDocument document(6144);
    document["firmware_version"] = firmwareVersion;
    document["requested_revision"] = configRevision;
    AcquisitionStatus status;
    if (xQueuePeek(acquisitionStatus, &status, 0) == pdTRUE) {
        document["active_revision"] = status.active.revision;
        document["applied_revision"] = status.appliedRevision;
        document["config_pending"] = status.appliedRevision != configRevision;
        writeAcquisitionConfig(document.createNestedObject("active_acquisition"),
            status.active.acquisition);
        JsonObject amplifiers = document.createNestedObject("amplifiers");
        for (unsigned i = 0; i < 2; ++i) {
            JsonObject amplifier = amplifiers.createNestedObject(i == 0 ? "A" : "B");
            amplifier["state"] = stateName(status.states[i]);
            if (status.selectedGains[i] != 0) {
                amplifier["selected_gain"] = status.selectedGains[i];
                amplifier["selected_channel"] = status.selectedGains[i] == 32 ? "B" : "A";
            }
            Sample sample;
            if (xQueuePeek(latestSamples[i], &sample, 0) == pdTRUE) {
                writeSampleStatus(amplifier.createNestedObject("last_sample"), sample);
            } else {
                amplifier["last_sample"] = nullptr;
            }
        }
    } else {
        document["active_revision"] = nullptr;
        document["applied_revision"] = nullptr;
        document["config_pending"] = true;
        document["active_acquisition"] = nullptr;
        document["amplifiers"] = nullptr;
    }
    const bool connected = WiFi.status() == WL_CONNECTED;
    document["wifi"]["connected"] = connected;
    if (connected) {
        document["wifi"]["ip"] = WiFi.localIP().toString();
        document["wifi"]["rssi_dbm"] = WiFi.RSSI();
    }
    document["csv"]["filename"] = filename;
    document["csv"]["batch_rows"] = batchRows;
    document["csv"]["queue_depth"] = uxQueueMessagesWaiting(samples);
    document["csv"]["queue_capacity"] = config::queueSize;
    document["csv"]["dropped_samples"] = droppedSamples.load();
    document["csv"]["upload_failures"] = uploadFailures;
    if (lastUploadError.isEmpty()) {
        document["csv"]["last_upload_error"] = nullptr;
    } else {
        document["csv"]["last_upload_error"] = lastUploadError;
    }
    document["hx711_timeouts"] = hx711Timeouts.load();
    sendJson(200, document);
}

void serveConfig() {
    DynamicJsonDocument document(configJsonCapacity);
    writeRuntimeConfig(document.to<JsonObject>(), settings);
    sendJson(200, document);
}

void patchConfig() {
    String contentType = server.header("Content-Type");
    const int separator = contentType.indexOf(';');
    if (separator >= 0) {
        contentType = contentType.substring(0, separator);
    }
    contentType.trim();
    if (!contentType.equalsIgnoreCase("application/json")) {
        sendError(415, "Use Content-Type: application/json.");
        return;
    }
    const String body = server.arg("plain");
    if (body.length() > maxConfigBodyBytes) {
        sendError(413, "Config body exceeds 2048 bytes.");
        return;
    }
    RuntimeConfig next;
    std::string error;
    if (!parseConfigPatch(settings, std::string(body.c_str(), body.length()), next, error)) {
        sendError(400, error.c_str());
        return;
    }
    if (next == settings) {
        StaticJsonDocument<128> document;
        document["changed"] = false;
        document["revision"] = configRevision;
        sendJson(200, document);
        return;
    }
    const bool destinationChanged = next.csvDestination != settings.csvDestination;
    if (destinationChanged && batchRows > 0 && !flushBatch()) {
        sendError(503, "Cannot flush old CSV batch; configuration unchanged.");
        return;
    }
    DynamicJsonDocument document(configJsonCapacity);
    writeRuntimeConfig(document.to<JsonObject>(), next);
    if (document.overflowed()) {
        sendError(500, "Cannot allocate complete configuration.");
        return;
    }
    String saved;
    serializeJson(document, saved);
    if (preferences.putString("config", saved) != saved.length()) {
        sendError(500, "Failed to persist configuration; requested settings unchanged.");
        return;
    }
    const bool ntpChanged = next.ntpServer != settings.ntpServer;
    const bool acquisitionChanged = !(next.acquisition == settings.acquisition);
    settings = next;
    ++configRevision;
    if (destinationChanged) {
        headerPending = true;
    }
    if (ntpChanged) {
        configureNtp();
    }
    ConfigRequest request;
    request.acquisition = settings.acquisition;
    request.revision = configRevision;
    xQueueOverwrite(configRequests, &request);
    document.clear();
    document["changed"] = true;
    document["revision"] = configRevision;
    sendJson(acquisitionChanged ? 202 : 200, document);
}

void rotateCsv() {
    if (settings.csvDestination.empty()) {
        sendError(409, "Configure a CSV destination before rotating.");
        return;
    }
    timeval now;
    gettimeofday(&now, nullptr);
    if (now.tv_sec < earliestValidTime) {
        sendError(503, "Waiting for NTP time.");
        return;
    }
    if (!filename.isEmpty() && !flushBatch()) {
        sendError(503, "Cannot flush old CSV batch; file unchanged.");
        return;
    }
    startFile(now);
    StaticJsonDocument<192> document;
    document["filename"] = filename;
    sendJson(200, document);
}

void serveTime() {
    portENTER_CRITICAL(&timeSyncMux);
    const int64_t lastSync = lastSyncUptimeUs;
    portEXIT_CRITICAL(&timeSyncMux);
    timeval now;
    const int result = gettimeofday(&now, nullptr);
    const int64_t uptimeUs = esp_timer_get_time();
    server.sendHeader("Cache-Control", "no-store");
    if (result != 0) {
        sendError(500, "Cannot read system time.");
        return;
    }
    char status[224];
    const int written = formatTimeStatusJson(
        static_cast<int64_t>(now.tv_sec) * 1000000 + now.tv_usec,
        uptimeUs, lastSync, status, sizeof(status));
    if (written < 0 || static_cast<size_t>(written) >= sizeof(status)) {
        sendError(500, "Cannot format time status.");
        return;
    }
    server.send(200, "application/json", status);
}

void setupWeb() {
    const char *headers[] = {"Content-Type"};
    server.collectHeaders(headers, 1);
    server.on("/", HTTP_GET, [] {
        server.send(200, "text/html", R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><title>RAWES Loadcell</title></head>
<body><h1>RAWES Loadcell</h1>
<p>Raw ADC counts only. Calibration belongs to the receiver.</p>
<p>Edit the configuration JSON. Empty inputs disable an amplifier.
Channel A supports gain 64/128; channel B supports only 32.
Settling accepts 0..4294967295 ms; the default is 400 ms.
Shorter delays may expose unsettled conversions (400 ms recommended at 10 SPS).
Sample interval is 10..60000 ms.</p>
<form id="config"><textarea id="settings" rows="24" cols="80"></textarea>
<br><button>Save configuration</button></form>
<button id="rotate">Rotate CSV file</button><pre id="result"></pre>
<p><a href="/api/status">Live status</a> |
<a href="/api/capabilities">Capabilities</a> | <a href="/time">Clock</a></p>
<script>
const editor = document.getElementById('settings');
const result = document.getElementById('result');
async function request(path, options) {
  const response = await fetch(path, options);
  const body = await response.json();
  if (!response.ok) throw new Error(body.error || response.statusText);
  return body;
}
async function load() {
  editor.value = JSON.stringify(await request('/api/config'), null, 2);
}
document.getElementById('config').onsubmit = async event => {
  event.preventDefault();
  try {
    const patch = JSON.parse(editor.value);
    result.textContent = JSON.stringify(await request('/api/config', {
      method: 'PATCH', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(patch)
    }), null, 2);
    await load();
  } catch (error) { result.textContent = error.message; }
};
document.getElementById('rotate').onclick = async () => {
  try {
    result.textContent = JSON.stringify(await request('/api/csv/rotate', {
      method: 'POST'
    }), null, 2);
  } catch (error) { result.textContent = error.message; }
};
load().catch(error => { result.textContent = error.message; });
</script></body></html>)HTML");
    });
    server.on("/api/config", HTTP_GET, serveConfig);
    server.on("/api/config", HTTP_PATCH, patchConfig);
    server.on("/api/status", HTTP_GET, serveStatus);
    server.on("/api/csv/rotate", HTTP_POST, rotateCsv);
    server.on("/time", HTTP_GET, serveTime);
    server.on("/api/capabilities", HTTP_GET, [] {
        StaticJsonDocument<1536> document;
        document["firmware_version"] = firmwareVersion;
        document["board"] = "lolin_d32_pro";
        document["max_config_body_bytes"] = maxConfigBodyBytes;
        document["sample_interval_ms"]["min"] = 10;
        document["sample_interval_ms"]["max"] = 60000;
        document["sample_interval_ms"]["default"] = 100;
        document["settle_ms"]["min"] = 0;
        document["settle_ms"]["max"] = UINT32_MAX;
        document["settle_ms"]["default"] = 400;
        document["settle_ms"]["recommended_at_10_sps"] = 400;
        document["settling_rate_assumption_sps"] = 10;
        document["csv_destination_max_length"] = 512;
        document["ntp_server_max_length"] = 253;
        JsonArray primaryGains = document["channels"]["A"].to<JsonArray>();
        primaryGains.add(64);
        primaryGains.add(128);
        document["channels"]["B"].to<JsonArray>().add(32);
        document["inputs_per_amplifier"]["min"] = 0;
        document["inputs_per_amplifier"]["max"] = 2;
        sendJson(200, document);
    });
    server.onNotFound([] { sendError(404, "Unknown API route or unsupported method."); });
    server.begin();
}
}

void setup() {
    Serial.begin(115200);
    if (!preferences.begin("rawes-loadcell", false)) {
        halt("Cannot open loadcell configuration in NVS.");
    }
    settings.csvDestination = LOADCELL_CSV_URL;
    if (preferences.isKey("config")) {
        RuntimeConfig loaded;
        std::string error;
        const String saved = preferences.getString("config");
        if (!parseConfigPatch(settings, saved.c_str(), loaded, error)) {
            Serial.println(error.c_str());
            halt("Invalid saved configuration in NVS.");
        }
        settings = loaded;
    }
    if (!validCsvDestination(settings.csvDestination)) {
        halt("Invalid CSV destination in build configuration.");
    }
    samples = xQueueCreate(config::queueSize, sizeof(Sample));
    configRequests = xQueueCreate(1, sizeof(ConfigRequest));
    acquisitionStatus = xQueueCreate(1, sizeof(AcquisitionStatus));
    for (unsigned i = 0; i < 2; ++i) {
        latestSamples[i] = xQueueCreate(1, sizeof(Sample));
    }
    if (samples == nullptr || configRequests == nullptr || acquisitionStatus == nullptr ||
            latestSamples[0] == nullptr || latestSamples[1] == nullptr ||
            !batch.reserve(config::batchSize * 128)) {
        halt("Cannot allocate acquisition/CSV buffers.");
    }
    ConfigRequest request;
    request.acquisition = settings.acquisition;
    request.revision = configRevision;
    xQueueOverwrite(configRequests, &request);
    scales[0].begin(config::liftDataPin, config::liftClockPin);
    scales[1].begin(config::dragDataPin, config::dragClockPin);

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    if (strlen(LOADCELL_WIFI_SSID) == 0) {
        Serial.println("Wi-Fi SSID missing: create include/local_config.h and rebuild.");
    } else {
        WiFi.begin(LOADCELL_WIFI_SSID, LOADCELL_WIFI_PASSWORD);
    }
    sntp_set_time_sync_notification_cb(onTimeSynchronized);
    configureNtp();
    setupWeb();
    setupOTA();
    if (xTaskCreatePinnedToCore(acquireSamples, "loadcell_sampling", 4096,
            nullptr, 1, nullptr, 1) != pdPASS) {
        halt("Cannot create loadcell sampling task.");
    }
    Serial.println("RAWES loadcell started; web configuration on port 88.");
}

void loop() {
    handleOTAClient();
    server.handleClient();
    static bool wasConnected = false;
    const bool connected = WiFi.status() == WL_CONNECTED;
    if (connected != wasConnected) {
        Serial.println(connected ? "Wi-Fi connected: " + WiFi.localIP().toString() :
            "Wi-Fi disconnected; CSV upload paused.");
        wasConnected = connected;
    }
    if (filename.isEmpty() && !settings.csvDestination.empty()) {
        timeval now;
        gettimeofday(&now, nullptr);
        if (now.tv_sec >= earliestValidTime) {
            startFile(now);
        }
    }
    if (!filename.isEmpty() && !settings.csvDestination.empty()) {
        Sample sample;
        while (batchRows < config::batchSize && xQueueReceive(samples, &sample, 0) == pdTRUE) {
            appendSample(sample);
        }
        if ((headerPending || batchRows == config::batchSize) &&
                millis() - lastPostAttempt >= config::retryIntervalMs) {
            lastPostAttempt = millis();
            flushBatch(false);
        }
    }
    delay(2);
}
