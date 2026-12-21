@preconcurrency import AVFoundation
import Foundation
import UniformTypeIdentifiers

public enum RecorderEvent: Sendable {
    case segmentSaved
    case finished(id: String, error: String?)
}

// All writer and spool access is serialized, including asynchronous delegate output.
public final class SegmentedRecorder: NSObject, AVAssetWriterDelegate, @unchecked Sendable {
    private let queue = DispatchQueue(label: "camera.recording", qos: .userInitiated)
    private let writer: AVAssetWriter
    private let input: AVAssetWriterInput
    private let audioInput: AVAssetWriterInput
    private let spool: RecordingSpool
    private let event: @Sendable (RecorderEvent) -> Void
    private var finishing = false
    private var completed = false
    private var failure: String?
    private var startTime: CMTime?
    private var hasAudio = false
    private var clockMetadata: RecordingClockMetadata

    public init(
        info: RecordingInfo, root: URL, width: Int, height: Int,
        frameRate: Double, codec: AVVideoCodecType, bitrate: Int,
        event: @escaping @Sendable (RecorderEvent) -> Void
    ) throws {
        writer = AVAssetWriter(contentType: .mpeg4Movie)
        writer.outputFileTypeProfile = .mpeg4AppleHLS
        writer.preferredOutputSegmentInterval = CMTime(seconds: 2, preferredTimescale: 600)
        let settings: [String: Any] = [
            AVVideoCodecKey: codec,
            AVVideoWidthKey: width,
            AVVideoHeightKey: height,
            AVVideoCompressionPropertiesKey: [
                AVVideoAverageBitRateKey: bitrate,
                AVVideoExpectedSourceFrameRateKey: frameRate,
                AVVideoMaxKeyFrameIntervalDurationKey: 1,
                AVVideoAllowFrameReorderingKey: false,
            ],
        ]
        guard writer.canApply(outputSettings: settings, forMediaType: .video) else {
            throw CameraError.invalidRecording("The encoder does not support these recording settings.")
        }
        input = AVAssetWriterInput(mediaType: .video, outputSettings: settings)
        input.expectsMediaDataInRealTime = true
        input.mediaTimeScale = 60_000
        guard writer.canAdd(input) else {
            throw CameraError.invalidRecording("Cannot attach video encoder.")
        }
        writer.add(input)
        let audioSettings: [String: Any] = [
            AVFormatIDKey: kAudioFormatMPEG4AAC,
            AVSampleRateKey: 48_000,
            AVNumberOfChannelsKey: 1,
            AVEncoderBitRateKey: 128_000,
        ]
        guard writer.canApply(outputSettings: audioSettings, forMediaType: .audio) else {
            throw CameraError.invalidRecording("The encoder does not support AAC audio.")
        }
        audioInput = AVAssetWriterInput(mediaType: .audio, outputSettings: audioSettings)
        audioInput.expectsMediaDataInRealTime = true
        guard writer.canAdd(audioInput) else {
            throw CameraError.invalidRecording("Cannot attach audio encoder.")
        }
        writer.add(audioInput)
        spool = try RecordingSpool(root: root, info: info)
        clockMetadata = RecordingClockMetadata(
            schemaVersion: 1, recordingID: info.id, experimentID: info.experiment.id, anchors: []
        )
        self.event = event
        super.init()
        writer.delegate = self
    }

    /// Returns false on encoder backpressure; callers count the unaccepted frame.
    public func append(_ sample: CMSampleBuffer, hostTime: CMTime, clock: NTPClockSample) -> Bool {
        queue.sync {
            guard !finishing, !completed else { return false }
            if writer.status == .unknown {
                let timestamp = CMSampleBufferGetPresentationTimeStamp(sample)
                writer.initialSegmentStartTime = timestamp
                guard writer.startWriting() else {
                    finishWithError(writer.error?.localizedDescription ?? "Could not start the video encoder.")
                    return false
                }
                writer.startSession(atSourceTime: timestamp)
                startTime = timestamp
            }
            guard writer.status == .writing else {
                finishWithError(writer.error?.localizedDescription ?? "Video encoder stopped unexpectedly.")
                return false
            }
            guard input.isReadyForMoreMediaData else { return false }
            guard input.append(sample) else {
                finishWithError(writer.error?.localizedDescription ?? "Video encoder rejected a frame.")
                return false
            }
            let timestamp = CMSampleBufferGetPresentationTimeStamp(sample)
            let previous = clockMetadata.anchors.last
            if previous == nil || timestamp.seconds - Double(previous!.sourceTimeValue) / Double(previous!.sourceTimeScale) >= 2
                || previous?.synchronization.hostSeconds != clock.hostSeconds {
                guard hostTime.isNumeric, hostTime.seconds.isFinite else {
                    finishWithError("Camera timestamp cannot be mapped to the monotonic host clock.")
                    return false
                }
                clockMetadata.anchors.append(CaptureClockAnchor(
                    sourceTimeValue: timestamp.value, sourceTimeScale: timestamp.timescale,
                    hostSeconds: hostTime.seconds, utcSeconds: clock.utc(atHostTime: hostTime.seconds),
                    estimatedErrorSeconds: clock.estimatedError(atHostTime: hostTime.seconds),
                    synchronization: clock
                ))
                do { try spool.saveClockMetadata(clockMetadata) }
                catch { finishWithError(error.localizedDescription); return false }
            }
            return true
        }
    }

    /// Audio before the first video frame is preroll, not part of this recording.
    public func appendAudio(_ sample: CMSampleBuffer) -> Bool {
        queue.sync {
            guard !finishing, !completed else { return false }
            guard let startTime,
                  CMSampleBufferGetPresentationTimeStamp(sample) >= startTime else { return true }
            guard writer.status == .writing else {
                finishWithError(writer.error?.localizedDescription ?? "Audio encoder stopped unexpectedly.")
                return false
            }
            guard audioInput.isReadyForMoreMediaData else { return false }
            guard audioInput.append(sample) else {
                finishWithError(writer.error?.localizedDescription ?? "Audio encoder rejected a buffer.")
                return false
            }
            hasAudio = true
            return true
        }
    }

    public func finish() {
        queue.async {
            guard !self.finishing, !self.completed else { return }
            self.finishing = true
            guard self.writer.status == .writing else {
                self.finishWithError(self.writer.error?.localizedDescription ?? "Recording ended before its first frame.")
                return
            }
            guard self.hasAudio else {
                self.finishWithError("Recording received no microphone audio. Check microphone access and reconnect.")
                return
            }
            self.input.markAsFinished()
            self.audioInput.markAsFinished()
            self.writer.finishWriting {
                self.queue.async {
                    guard !self.completed else { return }
                    if self.writer.status != .completed {
                        self.finishWithError(self.writer.error?.localizedDescription ?? "Video finalization failed.")
                        return
                    }
                    do {
                        try self.spool.append(self.clockMetadata.trailer())
                        try self.spool.saveClockMetadata(self.clockMetadata)
                        try self.spool.append(Data(), final: true)
                        self.event(.segmentSaved)
                        self.completed = true
                        self.event(.finished(id: self.spool.info.id, error: nil))
                    } catch {
                        self.finishWithError(error.localizedDescription)
                    }
                }
            }
        }
    }

    private func finishWithError(_ detail: String) {
        guard !completed else { return }
        completed = true
        failure = detail
        if writer.status == .writing || writer.status == .unknown { writer.cancelWriting() }
        event(.finished(id: spool.info.id, error: detail))
    }

    public func assetWriter(_ writer: AVAssetWriter, didOutputSegmentData segmentData: Data, segmentType: AVAssetSegmentType) {
        let identity = ObjectIdentifier(writer)
        queue.async {
            guard ObjectIdentifier(self.writer) == identity, !self.completed, self.failure == nil else { return }
            do {
                switch segmentType {
                case .initialization:
                    let track = try MP4Box.videoTrack(in: segmentData)
                    self.clockMetadata.videoTrackID = track.id
                    self.clockMetadata.mediaTimeScale = track.scale
                case .separable:
                    if self.clockMetadata.firstMediaTime == nil, let trackID = self.clockMetadata.videoTrackID {
                        self.clockMetadata.firstMediaTime = try MP4Box.firstDecodeTime(in: segmentData, trackID: trackID)
                    }
                @unknown default:
                    throw CameraError.invalidRecording("Unknown native MP4 segment type.")
                }
                try self.spool.append(segmentData)
                try self.spool.saveClockMetadata(self.clockMetadata)
                self.event(.segmentSaved)
            } catch { self.finishWithError(error.localizedDescription) }
        }
    }
}
