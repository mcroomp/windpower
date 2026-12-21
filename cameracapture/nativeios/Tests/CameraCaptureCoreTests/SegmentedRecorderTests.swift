@preconcurrency import AVFoundation
import Foundation
import Testing
@testable import CameraCaptureCore

private func audioSample(frame: Int, sampleRate: Int = 48_000) throws -> CMSampleBuffer {
    let frameCount = 480
    var stream = AudioStreamBasicDescription(
        mSampleRate: Double(sampleRate), mFormatID: kAudioFormatLinearPCM,
        mFormatFlags: kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked,
        mBytesPerPacket: 4, mFramesPerPacket: 1, mBytesPerFrame: 4,
        mChannelsPerFrame: 1, mBitsPerChannel: 32, mReserved: 0
    )
    var format: CMAudioFormatDescription?
    try #require(CMAudioFormatDescriptionCreate(
        allocator: kCFAllocatorDefault, asbd: &stream, layoutSize: 0, layout: nil,
        magicCookieSize: 0, magicCookie: nil, extensions: nil, formatDescriptionOut: &format
    ) == noErr)
    var block: CMBlockBuffer?
    try #require(CMBlockBufferCreateWithMemoryBlock(
        allocator: kCFAllocatorDefault, memoryBlock: nil, blockLength: frameCount * 4,
        blockAllocator: kCFAllocatorDefault, customBlockSource: nil, offsetToData: 0,
        dataLength: frameCount * 4, flags: 0, blockBufferOut: &block
    ) == noErr)
    let data = try #require(block)
    let samples = (0..<frameCount).map { offset in
        Float(sin(2 * Double.pi * 440 * Double(frame * frameCount + offset) / Double(sampleRate)) * 0.25)
    }
    try samples.withUnsafeBytes { bytes in
        try #require(CMBlockBufferReplaceDataBytes(
            with: try #require(bytes.baseAddress), blockBuffer: data,
            offsetIntoDestination: 0, dataLength: frameCount * 4
        ) == noErr)
    }
    var timing = CMSampleTimingInfo(
        duration: CMTime(value: 1, timescale: Int32(sampleRate)),
        presentationTimeStamp: CMTime(value: Int64(sampleRate * 10 + frame * frameCount), timescale: Int32(sampleRate)),
        decodeTimeStamp: .invalid
    )
    var sample: CMSampleBuffer?
    var size = 4
    let audioFormat = try #require(format)
    try #require(CMSampleBufferCreateReady(
        allocator: kCFAllocatorDefault, dataBuffer: data, formatDescription: audioFormat,
        sampleCount: frameCount, sampleTimingEntryCount: 1, sampleTimingArray: &timing,
        sampleSizeEntryCount: 1, sampleSizeArray: &size, sampleBufferOut: &sample
    ) == noErr)
    return try #require(sample)
}

let syntheticCaptureClock = NTPClockSample(
    server: "test.invalid", hostSeconds: 100, utcSeconds: 1_800_000_000,
    roundTripSeconds: 0.01, rootDistanceSeconds: 0.005, stratum: 2
)

func recordSyntheticMovie(
    frameRate: Int, info: RecordingInfo, root: URL,
    clock: NTPClockSample = syntheticCaptureClock, codec: AVVideoCodecType = .h264
) async throws -> SavedRecording {
    let (events, continuation) = AsyncStream.makeStream(of: RecorderEvent.self)
    let recorder = try SegmentedRecorder(
        info: info, root: root, width: 640, height: 480,
        frameRate: Double(frameRate), codec: codec, bitrate: 4_000_000
    ) { event in
        continuation.yield(event)
        if case .finished = event { continuation.finish() }
    }
    var pixelBuffer: CVPixelBuffer?
    let status = CVPixelBufferCreate(
        kCFAllocatorDefault, 640, 480, kCVPixelFormatType_32BGRA,
        [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &pixelBuffer
    )
    #expect(status == kCVReturnSuccess)
    let buffer = try #require(pixelBuffer)
    CVPixelBufferLockBaseAddress(buffer, [])
    let address = try #require(CVPixelBufferGetBaseAddress(buffer))
    memset(address, 0, CVPixelBufferGetDataSize(buffer))
    CVPixelBufferUnlockBaseAddress(buffer, [])
    var description: CMVideoFormatDescription?
    #expect(CMVideoFormatDescriptionCreateForImageBuffer(
        allocator: kCFAllocatorDefault, imageBuffer: buffer, formatDescriptionOut: &description
    ) == noErr)
    let format = try #require(description)
    let refreshedClock = NTPClockSample(
        server: "refresh.invalid", hostSeconds: clock.hostSeconds + 2.5, utcSeconds: clock.utcSeconds + 2.625,
        roundTripSeconds: 0.008, rootDistanceSeconds: 0.004, stratum: 2
    )
    var nextAudioFrame = 0
    for frame in 0..<(frameRate * 3) {
        var sample: CMSampleBuffer?
        var timing = CMSampleTimingInfo(
            duration: CMTime(value: 1, timescale: Int32(frameRate)),
            presentationTimeStamp: CMTime(value: Int64(frameRate * 10 + frame), timescale: Int32(frameRate)),
            decodeTimeStamp: .invalid
        )
        #expect(CMSampleBufferCreateReadyWithImageBuffer(
            allocator: kCFAllocatorDefault, imageBuffer: buffer, formatDescription: format,
            sampleTiming: &timing, sampleBufferOut: &sample
        ) == noErr)
        let ready = try #require(sample)
        let hostTime = CMTime(seconds: clock.hostSeconds + Double(frame) / Double(frameRate), preferredTimescale: 60_000)
        let currentClock = frame >= frameRate * 5 / 2 ? refreshedClock : clock
        var accepted = recorder.append(ready, hostTime: hostTime, clock: currentClock)
        for _ in 0..<1000 where !accepted {
            try await Task.sleep(for: .milliseconds(2))
            accepted = recorder.append(ready, hostTime: hostTime, clock: currentClock)
        }
        try #require(accepted, "Encoder did not accept a synthetic frame within two seconds.")
        while Double(nextAudioFrame) / 100 <= Double(frame + 1) / Double(frameRate), nextAudioFrame < 300 {
            let audio = try audioSample(frame: nextAudioFrame)
            var acceptedAudio = recorder.appendAudio(audio)
            for _ in 0..<1000 where !acceptedAudio {
                try await Task.sleep(for: .milliseconds(2))
                acceptedAudio = recorder.appendAudio(audio)
            }
            try #require(acceptedAudio, "AAC encoder did not accept an audio buffer within two seconds.")
            nextAudioFrame += 1
        }
    }
    recorder.finish()
    var completed = false
    for await event in events {
        if case .finished(_, let error) = event {
            try #require(error == nil, "Native writer failed: \(error ?? "")")
            completed = true
        }
    }
    #expect(completed)
    let saved = try #require(RecordingSpool.recordings(in: root).first)
    #expect(saved.completed)
    #expect(saved.chunks.count >= 4, "Expected initialization, multiple media segments, and final marker.")
    return saved
}

@Test(.timeLimit(.minutes(1)), arguments: [120, 240])
func nativeSegmentsProduceReadableHighFrameRateMovie(frameRate: Int) async throws {
    let root = recordingTestRoot()
    defer { try? FileManager.default.removeItem(at: root) }
    let info = RecordingInfo(
        deviceID: "test", experiment: Experiment(id: UUID(), name: "Synthetic \(frameRate) fps"),
        server: try CameraServer.baseURL("http://rotor.local:9080")
    )
    let clock = syntheticCaptureClock
    let saved = try await recordSyntheticMovie(frameRate: frameRate, info: info, root: root)
    let asset = AVURLAsset(url: saved.movieURL)
    let tracks = try await asset.loadTracks(withMediaType: .video)
    let track = try #require(tracks.first)
    let rate = try await track.load(.nominalFrameRate)
    let duration = try await asset.load(.duration)
    #expect(abs(rate - Float(frameRate)) < 0.1)
    #expect(abs(duration.seconds - 3) < 0.02, "High-frame-rate video must remain real-time, not slow-motion.")
    let reader = try AVAssetReader(asset: asset)
    let output = AVAssetReaderTrackOutput(track: track, outputSettings: nil)
    reader.add(output)
    try #require(reader.startReading())
    var frameCount = 0
    var previousTime: Double?
    var presentationTimes: [CMTime] = []
    while let sample = output.copyNextSampleBuffer() {
        let count = CMSampleBufferGetNumSamples(sample)
        frameCount += count
        if count > 0 {
            presentationTimes.append(CMSampleBufferGetPresentationTimeStamp(sample))
            let time = CMSampleBufferGetPresentationTimeStamp(sample).seconds
            if let previousTime {
                #expect(abs(time - previousTime - 1 / Double(frameRate)) < 1 / 60_000)
            }
            previousTime = time
        }
    }
    #expect(reader.status == .completed)
    #expect(frameCount == frameRate * 3)
    let audioTracks = try await asset.loadTracks(withMediaType: .audio)
    let audioTrack = try #require(audioTracks.first, "MP4 must contain microphone audio.")
    let audioReader = try AVAssetReader(asset: asset)
    let audioOutput = AVAssetReaderTrackOutput(track: audioTrack, outputSettings: [
        AVFormatIDKey: kAudioFormatLinearPCM,
        AVLinearPCMIsFloatKey: true,
        AVLinearPCMBitDepthKey: 32,
    ])
    audioReader.add(audioOutput)
    try #require(audioReader.startReading())
    var audioSamples = 0
    var firstAudioTime: Double?
    var audioEndTime = 0.0
    var hasNonzeroAudio = false
    while let sample = audioOutput.copyNextSampleBuffer() {
        let count = CMSampleBufferGetNumSamples(sample)
        guard count > 0 else { continue }
        audioSamples += count
        let time = CMSampleBufferGetPresentationTimeStamp(sample).seconds
        if firstAudioTime == nil { firstAudioTime = time }
        audioEndTime = time + CMSampleBufferGetDuration(sample).seconds
        if let block = CMSampleBufferGetDataBuffer(sample) {
            var bytes = [UInt8](repeating: 0, count: CMBlockBufferGetDataLength(block))
            try #require(CMBlockBufferCopyDataBytes(
                block, atOffset: 0, dataLength: bytes.count, destination: &bytes
            ) == noErr)
            hasNonzeroAudio = hasNonzeroAudio || bytes.contains { $0 != 0 }
        }
    }
    #expect(audioReader.status == .completed)
    #expect(audioSamples >= 48_000 * 3)
    #expect(abs(try #require(firstAudioTime)) < 0.05)
    #expect(abs(audioEndTime - 3) < 0.05)
    #expect(hasNonzeroAudio, "The AAC track must decode to actual audio, not an empty/silent placeholder.")
    let metadata = try JSONDecoder().decode(
        RecordingClockMetadata.self,
        from: Data(contentsOf: saved.directory.appendingPathComponent("timing.json"))
    )
    #expect(metadata.recordingID == info.id)
    #expect(metadata.experimentID == info.experiment.id)
    #expect(metadata.videoTrackID == UInt32(track.trackID))
    #expect(metadata.anchors.count == 3)
    let boxes = try MP4Box.parse(Data(contentsOf: saved.movieURL))
    let prft = boxes.filter { $0.type == "prft" }
    #expect(prft.count == metadata.anchors.count)
    for (box, anchor) in zip(prft, metadata.anchors) {
        #expect(box.payload[0] == 1)
        #expect(try NTPPacket.read(box.payload, at: 4, bytes: 4) == UInt64(track.trackID))
        let utc = NTPPacket.utc(try NTPPacket.read(box.payload, at: 8, bytes: 8), near: anchor.utcSeconds)
        let mediaTime = try NTPPacket.read(box.payload, at: 16, bytes: 8)
        #expect(abs(utc - anchor.utcSeconds) < 0.000001)
        #expect(mediaTime == (try metadata.mediaTime(for: anchor)))
        #expect(abs(Double(mediaTime - (try #require(metadata.firstMediaTime))) / Double(try #require(metadata.mediaTimeScale))
                    - (anchor.hostSeconds - clock.hostSeconds)) < 1 / 60_000)
    }
    let scale = Double(try #require(metadata.mediaTimeScale))
    let firstMovieSeconds = try #require(presentationTimes.first).seconds
    let firstMediaSeconds = Double(try #require(metadata.firstMediaTime)) / scale
    for (frame, time) in presentationTimes.enumerated() {
        // AVFoundation normalizes fragmented timestamps even without an edit list.
        let rawSeconds = time.seconds - firstMovieSeconds + firstMediaSeconds
        let anchor = try #require(metadata.anchors.last {
            Double(try metadata.mediaTime(for: $0)) / scale <= rawSeconds + 0.5 / scale
        })
        let utc = anchor.utcSeconds + rawSeconds - Double(try metadata.mediaTime(for: anchor)) / scale
        let expectedUTC = clock.utcSeconds + Double(frame) / Double(frameRate)
            + (frame >= frameRate * 5 / 2 ? 0.125 : 0)
        #expect(abs(utc - expectedUTC) < 1 / 60_000,
                "Every actual video sample must map to capture UTC across edit lists and NTP refreshes.")
    }
    let companion = try #require(boxes.first { $0.type == "uuid" && $0.payload.starts(with: RecordingClockMetadata.uuid) })
    let embedded = try JSONDecoder().decode(RecordingClockMetadata.self, from: Data(companion.payload.dropFirst(16)))
    #expect(embedded.anchors.count == metadata.anchors.count)
}

@Test(.timeLimit(.minutes(1)))
func stoppingBeforeFirstFrameReportsFailureWithoutFinalUpload() async throws {
    let root = recordingTestRoot()
    defer { try? FileManager.default.removeItem(at: root) }
    let info = RecordingInfo(
        deviceID: "test", experiment: Experiment(id: UUID(), name: "No frames"),
        server: try CameraServer.baseURL("http://rotor.local:9080")
    )
    let (events, continuation) = AsyncStream.makeStream(of: RecorderEvent.self)
    let recorder = try SegmentedRecorder(
        info: info, root: root, width: 640, height: 480,
        frameRate: 30, codec: .h264, bitrate: 4_000_000
    ) { event in
        continuation.yield(event)
        if case .finished = event { continuation.finish() }
    }
    recorder.finish()
    var reportedFailure = false
    for await event in events {
        if case .finished(_, let error) = event { reportedFailure = error != nil }
    }
    #expect(reportedFailure)
    let saved = try #require(RecordingSpool.recordings(in: root).first)
    #expect(!saved.completed)
    #expect(saved.pending.isEmpty)
}
