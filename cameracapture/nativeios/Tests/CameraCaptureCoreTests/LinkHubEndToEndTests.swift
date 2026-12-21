@preconcurrency import AVFoundation
import Foundation
import Testing
@testable import CameraCaptureCore

private struct FinalizationStatus: Decodable {
    struct Artifact: Decodable {
        let id: String
        let state: String
        let phase: String
        let error: String?
    }
    let complete: Bool
    let tasks: [Artifact]
}

private struct FinalizationResponse: Decodable {
    let finalization: FinalizationStatus
}

private struct CameraStatus: Decodable {
    struct Video: Decodable {
        let stream: String
        let bytes: UInt64
        let chunks: UInt64
    }
    let videos: [Video]
}

private struct UploadJournalBatch: Decodable {
    struct Record: Decodable {
        struct Event: Decodable {
            struct Fields: Decodable {
                struct Transaction: Decodable {
                    let send_seconds: Double?
                    let acknowledgement_wait_seconds: Double?
                    let request_body_bytes_sent: Int64
                }
                let stream: String
                let sequence: Int
                let bytes: Int
                let elapsed_seconds: Double
                let status_code: Int?
                let error: String?
                let transactions: [Transaction]
            }
            let source_sequence: Int
            let correlation_id: UUID
            let fields: Fields
        }
        let data: Event
    }
    let records: [Record]
}

private func serviceRequest(
    _ base: URL, _ path: String, method: String = "GET", body: [String: String]? = nil,
    query: [URLQueryItem] = []
) async throws -> Data {
    var request = URLRequest(url: base.appendingPathComponent(path).appending(queryItems: query))
    request.httpMethod = method
    request.timeoutInterval = 30
    if let body {
        request.setValue("application/json", forHTTPHeaderField: "Content-Type")
        request.httpBody = try JSONEncoder().encode(body)
    }
    let (data, response) = try await URLSession.shared.data(for: request)
    let http = try #require(response as? HTTPURLResponse)
    try #require((200..<300).contains(http.statusCode),
                 "\(method) \(path): HTTP \(http.statusCode): \(String(decoding: data.prefix(2048), as: UTF8.self))")
    return data
}

private func assertPlayback(_ url: URL, frameRate: Int) async throws {
    let asset = AVURLAsset(url: url)
    let videoTracks = try await asset.loadTracks(withMediaType: .video)
    let audioTracks = try await asset.loadTracks(withMediaType: .audio)
    let video = try #require(videoTracks.first)
    let audio = try #require(audioTracks.first)
    #expect(abs(try await video.load(.nominalFrameRate) - Float(frameRate)) < 0.1)
    #expect(abs(try await asset.load(.duration).seconds - 3) < 0.1)
    for (track, expected) in [(video, frameRate * 3), (audio, 48_000 * 3)] {
        let reader = try AVAssetReader(asset: asset)
        let settings: [String: Any]? = track === video ? nil : [
            AVFormatIDKey: kAudioFormatLinearPCM,
            AVLinearPCMIsFloatKey: true,
            AVLinearPCMBitDepthKey: 32,
        ]
        let output = AVAssetReaderTrackOutput(track: track, outputSettings: settings)
        reader.add(output)
        try #require(reader.startReading())
        var samples = 0
        while let sample = output.copyNextSampleBuffer() {
            samples += CMSampleBufferGetNumSamples(sample)
        }
        try #require(reader.status == .completed, "\(reader.error?.localizedDescription ?? "Media read failed")")
        if track === video { #expect(samples == expected) }
        else { #expect(samples >= expected) }
    }
}

@Test(
    .serialized,
    .enabled(if: ProcessInfo.processInfo.environment["CAMERA_CAPTURE_LINKHUB_E2E_URL"] != nil),
    .timeLimit(.minutes(2)), arguments: [120, 240]
)
func nativeCameraUploadsToRustEndToEnd(frameRate: Int) async throws {
    let address = try #require(ProcessInfo.processInfo.environment["CAMERA_CAPTURE_LINKHUB_E2E_URL"])
    let base = try CameraServer.baseURL(address)
    try #require(["127.0.0.1", "localhost", "[::1]", "::1"].contains(base.host ?? ""),
                 "Use an isolated loopback LinkHub service without vehicle hardware.")
    let decoder = JSONDecoder()
    let before = try decoder.decode(HeartbeatResponse.self, from: await serviceRequest(base, "v1/experiment"))
    try #require(before.active == nil, "The end-to-end service already has an active experiment.")
    let clock = try await NTPClock.synchronize()
    let client = LinkHubClient(baseURL: base)
    let device = "iose2e"
    let details = CaptureDetails(width: 640, height: 480, frameRate: Double(frameRate), preview: nil)
    _ = try await client.heartbeat(deviceID: device, body: CameraHeartbeat(
        label: "Native Swift E2E", recording: nil, capture: details
    ))
    let started = try decoder.decode(HeartbeatResponse.self, from: await serviceRequest(
        base, "v1/experiment/start", method: "POST",
        body: ["name": "Native iOS E2E \(frameRate)", "description": "Synthetic native audio/video through real Rust HTTP upload and FFmpeg finalization."]
    ))
    let experiment = try #require(started.active)
    let id = experiment.id.uuidString.lowercased()
    let root = recordingTestRoot()
    defer { try? FileManager.default.removeItem(at: root) }
    do {
        let instruction = try await client.heartbeat(deviceID: device, body: CameraHeartbeat(
            label: "Native Swift E2E", recording: nil, capture: details
        ))
        try #require(instruction.active?.id == experiment.id)
        let info = RecordingInfo(deviceID: device, experiment: experiment, server: base)
        let codec: AVVideoCodecType = frameRate == 120 ? .h264 : .hevc
        let saved = try await recordSyntheticMovie(
            frameRate: frameRate, info: info, root: root, clock: clock, codec: codec
        )
        _ = try await client.heartbeat(deviceID: device, body: CameraHeartbeat(
            label: "Native Swift E2E", recording: experiment.id, capture: details
        ))
        let first = try #require(saved.pending.first)
        try await client.upload(recording: saved, chunk: first)
        try saved.acknowledge(first.sequence)
        try await client.upload(recording: saved, chunk: first)
        let invalid = UploadChunk(sequence: saved.chunks.count + 1, offset: 0, length: 0, final: false)
        await #expect(throws: CameraError.self) {
            try await client.upload(recording: saved, chunk: invalid)
        }
        await #expect(throws: CameraError.self) {
            try await client.sendUploadDiagnostics(recording: saved)
        }
        let journalQuery = [
            URLQueryItem(name: "source", value: "cameracapture.ios"),
            URLQueryItem(name: "limit", value: "10000"),
        ]
        let beforeDiagnostics = try decoder.decode(UploadJournalBatch.self, from: await serviceRequest(
            base, "v1/diagnostics/events", query: journalQuery
        ))
        #expect(!beforeDiagnostics.records.contains { $0.data.fields.stream == saved.id })

        let resumed = try #require(RecordingSpool.recordings(in: root).first)
        try #require(resumed.acknowledged == 1)
        for chunk in resumed.pending where !chunk.final {
            try await client.upload(recording: resumed, chunk: chunk)
            try resumed.acknowledge(chunk.sequence)
        }
        let original = try Data(contentsOf: saved.movieURL)
        let camera = try decoder.decode(CameraStatus.self, from: await serviceRequest(base, "v1/camera"))
        let received = try #require(camera.videos.first { $0.stream == saved.id })
        #expect(received.bytes == original.count, "Duplicate upload must not append duplicate media.")
        #expect(received.chunks == saved.chunks.count - 1)

        _ = try await serviceRequest(
            base, "v1/experiment/stop", method: "POST", body: ["experiment_id": id]
        )
        let stopped = try await client.heartbeat(deviceID: device, body: CameraHeartbeat(
            label: "Native Swift E2E", recording: experiment.id, capture: details
        ))
        #expect(stopped.active == nil)
        let final = try #require(saved.chunks.last)
        try #require(final.final && final.length == 0)
        try await client.upload(recording: resumed, chunk: final)
        try resumed.acknowledge(final.sequence)
        try await client.upload(recording: resumed, chunk: final)
        try await client.sendUploadDiagnostics(recording: resumed)
        try await client.sendUploadDiagnostics(recording: resumed)
        let journal = try decoder.decode(UploadJournalBatch.self, from: await serviceRequest(
            base, "v1/diagnostics/events", query: journalQuery
        ))
        let uploads = journal.records.map(\.data).filter { $0.fields.stream == saved.id }
        #expect(uploads.count == saved.chunks.count + 3)
        #expect(Set(uploads.map(\.source_sequence)).count == uploads.count)
        #expect(uploads.allSatisfy { $0.correlation_id == experiment.id && $0.fields.elapsed_seconds > 0 })
        let failure = try #require(uploads.first { $0.fields.sequence == invalid.sequence })
        #expect(failure.fields.status_code == 409)
        #expect(failure.fields.error != nil)
        let media = uploads.filter { $0.fields.bytes > 0 }
        #expect(!media.isEmpty)
        for upload in media {
            let timing = try #require(upload.fields.transactions.last)
            #expect(try #require(timing.send_seconds) >= 0)
            #expect(try #require(timing.acknowledgement_wait_seconds) >= 0)
            #expect(timing.request_body_bytes_sent > 0)
        }

        var status = try decoder.decode(FinalizationResponse.self, from: await serviceRequest(
            base, "v1/experiment/\(id)/finalization"
        )).finalization
        for _ in 0..<100 where !status.complete {
            try await Task.sleep(for: .milliseconds(100))
            status = try decoder.decode(FinalizationResponse.self, from: await serviceRequest(
                base, "v1/experiment/\(id)/finalization"
            )).finalization
        }
        let phone = try #require(status.tasks.first { $0.id == "phone:\(device)" })
        try #require(phone.state == "complete", "\(phone.phase): \(phone.error ?? "Phone artifact did not finish")")
        #expect(status.tasks.first { $0.id == "journal" }?.state == "complete")
        let files = "v1/experiment/\(id)/files"
        let source = try await serviceRequest(base, "\(files)/video-\(saved.id).source.mp4")
        #expect(source == original, "Server must retain the exact timestamped original.")
        let playback = try await serviceRequest(base, "\(files)/video-\(saved.id).mp4")
        let playbackURL = root.appendingPathComponent("indexed.mp4")
        try playback.write(to: playbackURL)
        try await assertPlayback(playbackURL, frameRate: frameRate)
        let listing = String(decoding: try await serviceRequest(base, files), as: UTF8.self)
        #expect(listing.contains("video-\(saved.id).source.mp4"))
        #expect(try RecordingSpool.uploadQueue(in: root).isEmpty)
        #expect(!FileManager.default.fileExists(atPath: saved.directory.path))
        print("E2E passed: \(frameRate) frames per second, \(codec.rawValue), AAC, NTP \(clock.server); experiment \(id), stream \(saved.id).")
        try await client.disconnect(deviceID: device)
    } catch {
        do {
            _ = try await serviceRequest(base, "v1/experiment/stop", method: "POST", body: ["experiment_id": id])
            _ = try await serviceRequest(base, "v1/experiment/\(id)/finalization/cancel", method: "POST")
            try await client.disconnect(deviceID: device)
        } catch {
            Issue.record("End-to-end cleanup failed: \(error)")
        }
        throw error
    }
}
