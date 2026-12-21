import CoreMedia
import Foundation
import Testing
@testable import CameraCaptureCore

func recordingTestRoot() -> URL {
    URL(fileURLWithPath: #filePath).deletingLastPathComponent()
        .appendingPathComponent("../../../../tmp", isDirectory: true).standardizedFileURL
        .appendingPathComponent("nativeios-tests-\(UUID().uuidString)", isDirectory: true)
}

@Test func validModeCombinationsAndFractionalRates() {
    let mode = CaptureMode(id: 0, width: 1920, height: 1080, ranges: [
        FrameRateRange(minimum: 29.97, maximum: 59.94),
        FrameRateRange(minimum: 120, maximum: 240),
    ])
    #expect(mode.frameRates == [29.97, 30, 50, 59.94, 120, 200, 240])
    #expect(!mode.supports(60))
    #expect(!mode.supports(.nan))
    #expect(!mode.supports(.infinity))
}

@Test(arguments: [30, 60, 120, 240])
func frameDurationPreservesExactHighFrameRateLimit(rate: Int32) throws {
    let minimum = CMTime(value: 1, timescale: rate)
    let duration = try captureFrameDuration(
        for: Double(rate), minimum: minimum, maximum: CMTime(value: 1, timescale: 15)
    )
    #expect(CMTimeCompare(duration, minimum) == 0)
}

@Test func frameDurationPreservesFractionalEndpointsAndInteriorRates() throws {
    let minimum = CMTime(value: 1001, timescale: 60_000)
    let maximum = CMTime(value: 1001, timescale: 30_000)
    #expect(try captureFrameDuration(for: 1 / minimum.seconds, minimum: minimum, maximum: maximum) == minimum)
    #expect(try captureFrameDuration(for: 1 / maximum.seconds, minimum: minimum, maximum: maximum) == maximum)
    let interior = try captureFrameDuration(for: 50, minimum: minimum, maximum: maximum)
    #expect(CMTimeCompare(interior, CMTime(value: 1, timescale: 50)) == 0)
    for rate in [0, -1, 15, 60, Double.nan, Double.infinity] {
        #expect(throws: CameraError.self) {
            try captureFrameDuration(for: rate, minimum: minimum, maximum: maximum)
        }
    }
}

@Test func protocolMatchesBrowserHeartbeat() throws {
    let heartbeat = CameraHeartbeat(
        label: "iPhone", recording: nil,
        capture: CaptureDetails(width: 1920, height: 1080, frameRate: 240, preview: nil)
    )
    let object = try #require(JSONSerialization.jsonObject(with: JSONEncoder().encode(heartbeat)) as? [String: Any])
    #expect(object["recording"] is NSNull)
    let capture = try #require(object["capture"] as? [String: Any])
    #expect(capture["frame_rate"] as? Double == 240)
    let response = try JSONDecoder().decode(
        HeartbeatResponse.self,
        from: Data(#"{"active":{"id":"01234567-89ab-cdef-0123-456789abcdef","name":"Rotor","extra":true}}"#.utf8)
    )
    #expect(response.active?.name == "Rotor")
}

@Test func serverURLRequiresLocalHTTP() throws {
    let base = try CameraServer.baseURL(" http://rotor.local:9080/camera ")
    #expect(base.absoluteString == "http://rotor.local:9080")
    for input in ["https://rotor.local", "http://u:p@rotor.local", "http://rotor.local/other",
                  "http://rotor.local?x=1", "http://example.com", "http://8.8.8.8", "http://[2001:4860:4860::8888]"] {
        #expect(throws: CameraError.self) { try CameraServer.baseURL(input) }
    }
    for host in ["192.168.1.20", "10.0.0.1", "172.16.0.1", "172.31.255.254", "169.254.1.2",
                 "127.0.0.1", "[fd00::1]", "[fe80::1]", "[::1]", "rotor.local", "rotor"] {
        #expect(try CameraServer.baseURL("http://\(host):9080").scheme == "http")
    }
    for host in ["172.15.0.1", "172.32.0.1", "192.169.1.20", "[fe00::1]"] {
        #expect(throws: CameraError.self) { try CameraServer.baseURL("http://\(host):9080") }
    }
    let url = CameraServer.uploadURL(base: base, experiment: UUID(), stream: "phone-1234", sequence: 2, final: true)
    #expect(URLComponents(url: url, resolvingAgainstBaseURL: false)?.query == "seq=2&final=true")
}

@Test func scanningDualCameraQRUsesAdvertisedHTTPPort() throws {
    for host in ["rotor.local", "192.168.1.20", "[fd00::20]"] {
        var qr = URLComponents(string: "https://\(host):9443/camera")!
        qr.queryItems = [URLQueryItem(name: "native_http", value: "http://\(host):9080/camera")]
        let scanned = try ScannedCameraPairing(payload: qr.url!.absoluteString)
        #expect(scanned.server.scheme == "http")
        #expect(scanned.server.port == 9080)
        #expect(scanned.server.path.isEmpty)
    }
    let direct = try ScannedCameraPairing(payload: "http://192.168.1.20:9080/camera")
    #expect(direct.server.absoluteString == "http://192.168.1.20:9080")
}

@Test func scanningRejectsMissingAmbiguousOrRemoteHTTPDetails() {
    for payload in [
        "not a URL", "https://rotor.local:9443/camera", "rawes-camera://connect",
        "https://rotor.local:9443/camera?native_http=http%3A%2F%2Fother.local%3A9080",
        "https://rotor.local:9443/camera?native_http=http%3A%2F%2Frotor.local%3A9080&native_http=http%3A%2F%2Frotor.local%3A9081",
        "https://example.com/camera?native_http=http%3A%2F%2Fexample.com",
        "https://rotor.local:9443/other?native_http=http%3A%2F%2Frotor.local%3A9080",
        "https://rotor.local:9443/camera?native_http=https%3A%2F%2Frotor.local%3A9443",
    ] {
        #expect(throws: CameraError.self) {
            try ScannedCameraPairing(payload: payload)
        }
    }
}

@Test func durableSegmentsResumeWithoutDuplicatingAcknowledgedData() throws {
    let root = recordingTestRoot()
    defer { try? FileManager.default.removeItem(at: root) }
    let info = RecordingInfo(
        deviceID: "12345678", experiment: Experiment(id: UUID(), name: "Test"),
        server: try CameraServer.baseURL("http://rotor.local:9080")
    )
    let spool = try RecordingSpool(root: root, info: info)
    try spool.append(Data("initialization".utf8))
    try spool.append(Data("media".utf8))
    try spool.append(Data(), final: true)
    let saved = try #require(RecordingSpool.recordings(in: root).first)
    #expect(saved.completed)
    #expect(saved.info.id.count <= 32)
    #expect(try saved.data(for: saved.chunks[1]) == Data("media".utf8))
    #expect(try saved.data(for: saved.chunks[2]).isEmpty)
    try saved.acknowledge(0)
    #expect(throws: CameraError.self) { try saved.acknowledge(0) }
    let recovered = try #require(RecordingSpool.recordings(in: root).first)
    #expect(recovered.pending.map(\.sequence) == [1, 2])
    #expect(try Data(contentsOf: recovered.movieURL) == Data("initializationmedia".utf8))
    #expect(throws: CameraError.self) { try spool.append(Data("late".utf8)) }
}

@Test func largeSegmentsSplitIntoOrderedBoundedUploads() throws {
    let root = recordingTestRoot()
    defer { try? FileManager.default.removeItem(at: root) }
    let info = RecordingInfo(
        deviceID: "test", experiment: Experiment(id: UUID(), name: "Large segment"),
        server: try CameraServer.baseURL("http://rotor.local:9080")
    )
    let spool = try RecordingSpool(root: root, info: info)
    let data = Data(repeating: 42, count: RecordingSpool.maximumUploadChunkBytes + 123)
    try spool.append(data)
    try spool.append(Data(), final: true)
    let saved = try #require(RecordingSpool.recordings(in: root).first)
    #expect(saved.chunks.map(\.sequence) == [0, 1, 2])
    #expect(saved.chunks.allSatisfy { $0.length <= RecordingSpool.maximumUploadChunkBytes })
    #expect(saved.chunks.map(\.final) == [false, false, true])
    let reconstructed = try saved.chunks.reduce(into: Data()) { $0.append(try saved.data(for: $1)) }
    #expect(reconstructed == data)
}

@Test func uploadQueueDeletesOnlyFinalAcknowledgedRecordings() throws {
    let root = recordingTestRoot()
    defer { try? FileManager.default.removeItem(at: root) }
    let info = RecordingInfo(
        deviceID: "buffer", experiment: Experiment(id: UUID(), name: "Temporary"),
        server: try CameraServer.baseURL("http://rotor.local:9080")
    )
    let spool = try RecordingSpool(root: root, info: info)
    try spool.append(Data("media".utf8))
    var saved = try #require(RecordingSpool.uploadQueue(in: root).first)
    try saved.acknowledge(0)
    // A fully drained active recording can still append more fragments.
    #expect(try RecordingSpool.uploadQueue(in: root).map(\.id) == [info.id])
    try spool.append(Data(), final: true)
    try Data("clock metadata".utf8).write(to: spool.directory.appendingPathComponent("timing.json"))
    saved = try #require(RecordingSpool.uploadQueue(in: root).first)
    #expect(saved.pending.map(\.sequence) == [1])
    #expect(FileManager.default.fileExists(atPath: saved.movieURL.path))
    try saved.acknowledge(1)

    let interrupted = try RecordingSpool(root: root, info: RecordingInfo(
        deviceID: "buffer", experiment: Experiment(id: UUID(), name: "Interrupted"),
        server: info.server
    ))
    try interrupted.append(Data("pending".utf8))
    // Reopening the queue also cleans up a final acknowledgement persisted before a restart.
    #expect(try RecordingSpool.uploadQueue(in: root).map(\.id) == [interrupted.info.id])
    #expect(!FileManager.default.fileExists(atPath: saved.directory.path))
    #expect(FileManager.default.fileExists(atPath: interrupted.directory.appendingPathComponent("video.mp4").path))
}
