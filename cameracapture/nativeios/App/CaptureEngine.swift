@preconcurrency import AVFoundation
import CameraCaptureCore
import CoreImage
import UIKit

struct CameraLens: Identifiable {
    let id: String
    let name: String
}

enum CaptureEvent: Sendable {
    case segmentSaved
    case recordingFinished(String, String?)
    case statistics(rate: Double, dropped: Int)
    case audioDropped(Int)
    case interrupted(String)
}

final class CaptureEngine: NSObject, @unchecked Sendable {
    let session = AVCaptureSession()
    private let queue = DispatchQueue(label: "camera.capture", qos: .userInitiated)
    private let output = AVCaptureVideoDataOutput()
    private let audioOutput = AVCaptureAudioDataOutput()
    private let context = CIContext()
    private let event: @Sendable (CaptureEvent) -> Void
    private var device: AVCaptureDevice?
    private var mode: CaptureMode?
    private var requestedRate = 30.0
    private var lastPixelBuffer: CVPixelBuffer?
    private var recorder: SegmentedRecorder?
    private var windowStart: Double?
    private var frames = 0
    private var dropped = 0
    private var droppedAudio = 0
    private var measuredRate = 0.0
    private var observers: [NSObjectProtocol] = []
    private var synchronizedClock: NTPClockSample?

    init(event: @escaping @Sendable (CaptureEvent) -> Void) {
        self.event = event
        super.init()
        let notifications: [(Notification.Name, String)] = [
            (.AVCaptureSessionWasInterrupted, "Camera capture was interrupted. Keep the app foregrounded and unlock the phone."),
            (.AVCaptureSessionRuntimeError, "Camera runtime error. Disconnect and reconnect the camera."),
        ]
        for (name, message) in notifications {
            observers.append(NotificationCenter.default.addObserver(
                forName: name, object: session, queue: nil
            ) { [weak self] notification in
                let detail = (notification.userInfo?[AVCaptureSessionErrorKey] as? NSError)?.localizedDescription
                self?.event(.interrupted(detail ?? message))
                self?.stopRecording()
            })
        }
    }

    deinit {
        for observer in observers { NotificationCenter.default.removeObserver(observer) }
    }

    static var lenses: [CameraLens] {
        discovery.devices.map { CameraLens(id: $0.uniqueID, name: $0.localizedName) }
    }

    private static var discovery: AVCaptureDevice.DiscoverySession {
        AVCaptureDevice.DiscoverySession(
            deviceTypes: [.builtInWideAngleCamera, .builtInUltraWideCamera, .builtInTelephotoCamera],
            mediaType: .video, position: .unspecified
        )
    }

    func configure(lensID: String, modeID: Int?, rate: Double?) async throws -> [CaptureMode] {
        try await withCheckedThrowingContinuation { continuation in
            queue.async {
                do {
                    guard self.recorder == nil else {
                        throw CameraError.invalidRecording("Capture settings are locked while recording.")
                    }
                    guard let camera = Self.discovery.devices.first(where: { $0.uniqueID == lensID }) else {
                        throw CameraError.invalidRecording("The selected camera is unavailable.")
                    }
                    let modes = camera.formats.enumerated().compactMap { index, format -> CaptureMode? in
                        // This first release records SDR. Exclude HDR-only pixel formats.
                        let subtype = CMFormatDescriptionGetMediaSubType(format.formatDescription)
                        guard [kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange,
                               kCVPixelFormatType_420YpCbCr8BiPlanarFullRange].contains(subtype) else { return nil }
                        let size = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
                        let ranges = format.videoSupportedFrameRateRanges.map {
                            FrameRateRange(minimum: $0.minFrameRate, maximum: $0.maxFrameRate)
                        }
                        return CaptureMode(id: index, width: Int(size.width), height: Int(size.height), ranges: ranges)
                    }.sorted {
                        if $0.width != $1.width { return $0.width > $1.width }
                        if $0.height != $1.height { return $0.height > $1.height }
                        return ($0.frameRates.last ?? 0) > ($1.frameRates.last ?? 0)
                    }
                    guard let selected = modeID.flatMap({ id in modes.first { $0.id == id } })
                        ?? modes.first(where: { $0.width == 1920 && $0.height == 1080 && $0.supports(30) })
                        ?? modes.first else {
                        throw CameraError.invalidRecording("This lens has no supported SDR capture formats.")
                    }
                    let fps = rate ?? (selected.supports(30) ? 30 : selected.frameRates.last ?? 30)
                    guard selected.supports(fps) else { throw CameraError.invalidFrameRate }
                    let format = camera.formats[selected.id]
                    guard let range = format.videoSupportedFrameRateRanges.first(where: {
                        fps >= $0.minFrameRate && fps <= $0.maxFrameRate
                    }) else { throw CameraError.invalidFrameRate }
                    let duration = try captureFrameDuration(
                        for: fps, minimum: range.minFrameDuration, maximum: range.maxFrameDuration
                    )
                    let input = try AVCaptureDeviceInput(device: camera)
                    guard let microphone = AVCaptureDevice.default(for: .audio) else {
                        throw CameraError.invalidRecording("No microphone is available.")
                    }
                    let microphoneInput = try AVCaptureDeviceInput(device: microphone)
                    self.session.beginConfiguration()
                    defer { self.session.commitConfiguration() }
                    self.session.sessionPreset = .inputPriority
                    for existing in self.session.inputs { self.session.removeInput(existing) }
                    guard self.session.canAddInput(input) else {
                        throw CameraError.invalidRecording("Cannot add the selected camera input.")
                    }
                    self.session.addInput(input)
                    guard self.session.canAddInput(microphoneInput) else {
                        throw CameraError.invalidRecording("Cannot add the microphone input.")
                    }
                    self.session.addInput(microphoneInput)
                    if self.session.outputs.isEmpty {
                        self.output.alwaysDiscardsLateVideoFrames = true
                        self.output.videoSettings = [
                            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
                        ]
                        self.output.setSampleBufferDelegate(self, queue: self.queue)
                        guard self.session.canAddOutput(self.output) else {
                            throw CameraError.invalidRecording("Cannot add the video capture output.")
                        }
                        self.session.addOutput(self.output)
                    }
                    if !self.session.outputs.contains(where: { $0 === self.audioOutput }) {
                        self.audioOutput.setSampleBufferDelegate(self, queue: self.queue)
                        guard self.session.canAddOutput(self.audioOutput) else {
                            throw CameraError.invalidRecording("Cannot add microphone capture output.")
                        }
                        self.session.addOutput(self.audioOutput)
                    }
                    try camera.lockForConfiguration()
                    defer { camera.unlockForConfiguration() }
                    camera.activeFormat = format
                    camera.automaticallyAdjustsVideoHDREnabled = false
                    if camera.activeFormat.isVideoHDRSupported { camera.isVideoHDREnabled = false }
                    camera.activeVideoMinFrameDuration = duration
                    camera.activeVideoMaxFrameDuration = duration
                    if camera.isExposureModeSupported(.continuousAutoExposure) {
                        camera.exposureMode = .continuousAutoExposure
                    }
                    if let connection = self.output.connection(with: .video) {
                        if connection.isVideoRotationAngleSupported(0) { connection.videoRotationAngle = 0 }
                        if connection.isVideoStabilizationSupported { connection.preferredVideoStabilizationMode = .off }
                    }
                    self.device = camera
                    self.mode = selected
                    self.requestedRate = fps
                    self.measuredRate = 0
                    self.windowStart = nil
                    self.dropped = 0
                    self.droppedAudio = 0
                    continuation.resume(returning: modes)
                } catch {
                    continuation.resume(throwing: error)
                }
            }
        }
    }

    func startSession() async {
        await withCheckedContinuation { continuation in
            queue.async {
                self.session.startRunning()
                continuation.resume()
            }
        }
    }

    func setClock(_ sample: NTPClockSample) async {
        await withCheckedContinuation { continuation in
            queue.async {
                self.synchronizedClock = sample
                continuation.resume()
            }
        }
    }

    func stopSession() async {
        await withCheckedContinuation { continuation in
            queue.async {
                self.session.stopRunning()
                self.lastPixelBuffer = nil
                continuation.resume()
            }
        }
    }

    func snapshot() async throws -> CaptureDetails {
        try await withCheckedThrowingContinuation { continuation in
            queue.async {
                guard let mode = self.mode else {
                    continuation.resume(throwing: CameraError.invalidRecording("Camera is not configured."))
                    return
                }
                var preview: String?
                if let buffer = self.lastPixelBuffer {
                    let image = CIImage(cvPixelBuffer: buffer)
                    let scale = min(1, 480 / max(image.extent.width, image.extent.height))
                    let resized = image.transformed(by: CGAffineTransform(scaleX: scale, y: scale))
                    guard let cgImage = self.context.createCGImage(resized, from: resized.extent),
                          let jpeg = UIImage(cgImage: cgImage).jpegData(compressionQuality: 0.6) else {
                        continuation.resume(throwing: CameraError.invalidRecording("Could not encode camera preview."))
                        return
                    }
                    let encoded = "data:image/jpeg;base64,\(jpeg.base64EncodedString())"
                    guard encoded.utf8.count <= 128 * 1024 else {
                        continuation.resume(throwing: CameraError.invalidRecording("Camera preview exceeds 128 KiB."))
                        return
                    }
                    preview = encoded
                }
                continuation.resume(returning: CaptureDetails(
                    width: mode.width, height: mode.height,
                    frameRate: self.measuredRate, preview: preview
                ))
            }
        }
    }

    func setShutter(reciprocal: Double?) async throws {
        try await withCheckedThrowingContinuation { (continuation: CheckedContinuation<Void, Error>) in
            queue.async {
                do {
                    guard let camera = self.device else {
                        throw CameraError.invalidRecording("Camera is not configured.")
                    }
                    try camera.lockForConfiguration()
                    defer { camera.unlockForConfiguration() }
                    if let reciprocal {
                        guard reciprocal.isFinite, reciprocal > 0, camera.isExposureModeSupported(.custom) else {
                            throw CameraError.invalidRecording("Manual shutter is unavailable.")
                        }
                        let duration = CMTime(seconds: 1 / reciprocal, preferredTimescale: 1_000_000_000)
                        guard duration >= camera.activeFormat.minExposureDuration,
                              duration <= camera.activeFormat.maxExposureDuration,
                              duration <= camera.activeVideoMaxFrameDuration else {
                            throw CameraError.invalidRecording("Shutter duration is outside this format's exposure/frame interval.")
                        }
                        camera.setExposureModeCustom(duration: duration, iso: AVCaptureDevice.currentISO)
                    } else {
                        guard camera.isExposureModeSupported(.continuousAutoExposure) else {
                            throw CameraError.invalidRecording("Automatic exposure is unavailable.")
                        }
                        camera.exposureMode = .continuousAutoExposure
                    }
                    continuation.resume()
                } catch { continuation.resume(throwing: error) }
            }
        }
    }

    func startRecording(info: RecordingInfo, root: URL, codec: AVVideoCodecType, bitrate: Int) async throws {
        try await withCheckedThrowingContinuation { (continuation: CheckedContinuation<Void, Error>) in
            queue.async { [self] in
                do {
                    guard self.recorder == nil, let mode = self.mode, self.session.isRunning,
                          let clock = self.synchronizedClock,
                          (0...120).contains(NTPClock.hostSeconds - clock.hostSeconds) else {
                        throw CameraError.invalidRecording("Camera is not ready or NTP synchronization is more than 120 seconds old.")
                    }
                    self.recorder = try SegmentedRecorder(
                        info: info, root: root, width: mode.width, height: mode.height,
                        frameRate: self.requestedRate, codec: codec, bitrate: bitrate
                    ) { [weak self] result in
                        guard let self else { return }
                        self.queue.async {
                            switch result {
                            case .segmentSaved:
                                self.event(.segmentSaved)
                            case .finished(let id, let error):
                                self.recorder = nil
                                self.event(.recordingFinished(id, error))
                            }
                        }
                    }
                    self.windowStart = nil
                    self.frames = 0
                    self.dropped = 0
                    self.droppedAudio = 0
                    self.event(.audioDropped(0))
                    continuation.resume()
                } catch { continuation.resume(throwing: error) }
            }
        }
    }

    func stopRecording() {
        queue.async { self.recorder?.finish() }
    }
}

extension CaptureEngine: AVCaptureVideoDataOutputSampleBufferDelegate, AVCaptureAudioDataOutputSampleBufferDelegate {
    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        if output === audioOutput {
            if let recorder, !recorder.appendAudio(sampleBuffer) {
                droppedAudio += 1
                event(.audioDropped(droppedAudio))
            }
            return
        }
        lastPixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer)
        let timestamp = CMSampleBufferGetPresentationTimeStamp(sampleBuffer)
        let seconds = timestamp.seconds
        var accepted = true
        if let recorder {
            guard let captureClock = session.synchronizationClock, let clock = synchronizedClock else {
                event(.interrupted("Capture-to-UTC clock mapping is unavailable. Reconnect to synchronize NTP."))
                stopRecording()
                return
            }
            let hostTime = CMSyncConvertTime(timestamp, from: captureClock, to: CMClockGetHostTimeClock())
            if !recorder.append(sampleBuffer, hostTime: hostTime, clock: clock) {
                dropped += 1
                accepted = false
            }
        }
        if accepted { frames += 1 }
        if let start = windowStart, seconds - start >= 2 {
            measuredRate = Double(max(0, frames - 1)) / (seconds - start)
            event(.statistics(rate: measuredRate, dropped: dropped))
            frames = 1
            windowStart = seconds
        } else if windowStart == nil {
            windowStart = seconds
            frames = 1
        }
    }

    func captureOutput(_ output: AVCaptureOutput, didDrop sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        dropped += 1
    }
}
