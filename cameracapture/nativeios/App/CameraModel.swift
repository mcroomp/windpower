import AVFoundation
import CameraCaptureCore
import SwiftUI
import VisionKit

@MainActor
final class CameraModel: ObservableObject {
    @Published var serverURL: String { didSet { UserDefaults.standard.set(serverURL, forKey: "serverURL") } }
    @Published var label: String { didSet { UserDefaults.standard.set(label, forKey: "cameraLabel") } }
    @Published var lensID: String
    @Published var modes: [CaptureMode] = []
    @Published var modeID = -1
    @Published var frameRate = 30.0
    @Published var codec = "hevc"
    @Published var bitrate = "50"
    @Published var shutter = ""
    @Published private(set) var connected = false
    @Published private(set) var busy = false
    @Published private(set) var recording: Experiment?
    @Published private(set) var finishing = false
    @Published private(set) var status = "Connect to LinkHub to enable the camera."
    @Published private(set) var error: String?
    @Published private(set) var measuredRate = 0.0
    @Published private(set) var droppedFrames = 0
    @Published private(set) var droppedAudioBuffers = 0
    @Published private(set) var pendingChunks = 0
    @Published private(set) var thermalWarning: String?
    @Published private(set) var clockStatus = "NTP: not synchronized"
    let lenses = CaptureEngine.lenses
    private let deviceID: String
    private let root: URL
    private var buffered: [SavedRecording] = []
    private var client: LinkHubClient?
    private var heartbeatTask: Task<Void, Never>?
    private var clockTask: Task<Void, Never>?
    private var uploadTask: Task<Void, Never>?
    private var recordingID: String?
    private var rejectedExperiments = Set<UUID>()
    private var blockedUploads = Set<String>()
    private var thermalObserver: NSObjectProtocol?
    lazy var engine = CaptureEngine { [weak self] event in
        DispatchQueue.main.async { self?.handle(event) }
    }

    init() {
        serverURL = UserDefaults.standard.string(forKey: "serverURL") ?? ""
        label = UserDefaults.standard.string(forKey: "cameraLabel") ?? UIDevice.current.name
        let existing = UserDefaults.standard.string(forKey: "cameraDeviceID")
        deviceID = existing ?? String(UUID().uuidString.replacingOccurrences(of: "-", with: "").prefix(8)).lowercased()
        UserDefaults.standard.set(deviceID, forKey: "cameraDeviceID")
        lensID = lenses.first?.id ?? ""
        root = URL.documentsDirectory.appendingPathComponent("Recordings", isDirectory: true)
        do {
            try FileManager.default.createDirectory(at: root, withIntermediateDirectories: true)
            var bufferRoot = root
            var resources = URLResourceValues()
            resources.isExcludedFromBackup = true
            try bufferRoot.setResourceValues(resources)
            refreshUploads()
        } catch { self.error = error.localizedDescription }
        thermalObserver = NotificationCenter.default.addObserver(
            forName: ProcessInfo.thermalStateDidChangeNotification, object: nil, queue: .main
        ) { [weak self] _ in
            Task { @MainActor in self?.updateThermalWarning() }
        }
        updateThermalWarning()
    }

    var selectedMode: CaptureMode? { modes.first { $0.id == modeID } }
    var settingsLocked: Bool { busy || recording != nil || finishing }

    func prepareQRScanning() async -> Bool {
        guard !connected, !settingsLocked else {
            error = "Disconnect the camera before scanning a LinkHub QR code."
            return false
        }
        busy = true
        defer { busy = false }
        guard DataScannerViewController.isSupported else {
            error = "Native QR scanning is unavailable on this device. Enter the LinkHub HTTP URL manually."
            return false
        }
        guard await AVCaptureDevice.requestAccess(for: .video) else {
            error = "Camera permission is required for QR scanning. Enable it in iPhone Settings or enter the URL manually."
            return false
        }
        guard DataScannerViewController.isAvailable else {
            error = "QR scanning is currently unavailable. Check camera restrictions or enter the URL manually."
            return false
        }
        return true
    }

    func acceptScannedQR(_ payload: String) throws {
        guard !connected, !settingsLocked else {
            throw CameraError.invalidRecording("Disconnect the camera before changing LinkHub pairing.")
        }
        let pairing = try ScannedCameraPairing(payload: payload)
        serverURL = pairing.server.absoluteString
        error = nil
        status = "LinkHub HTTP address scanned. Tap Connect on your trusted local Wi-Fi."
    }

    func connect() async {
        guard !busy, !connected else { return }
        busy = true
        defer { busy = false }
        error = nil
        do {
            let base = try CameraServer.baseURL(serverURL)
            guard await AVCaptureDevice.requestAccess(for: .video) else {
                throw CameraError.invalidRecording("Camera permission is required. Enable it in iPhone Settings.")
            }
            guard await AVCaptureDevice.requestAccess(for: .audio) else {
                throw CameraError.invalidRecording("Microphone permission is required to record audio. Enable it in iPhone Settings.")
            }
            clockStatus = "Synchronizing public NTP servers..."
            let synchronizedClock = try await NTPClock.synchronize()
            await engine.setClock(synchronizedClock)
            describeClock(synchronizedClock)
            uploadTask?.cancel()
            await uploadTask?.value
            uploadTask = nil
            client = LinkHubClient(baseURL: base)
            blockedUploads.removeAll()
            modes = try await engine.configure(lensID: lensID, modeID: nil, rate: nil)
            let defaultMode = modes.first { $0.width == 1920 && $0.height == 1080 && $0.supports(30) } ?? modes.first
            modeID = defaultMode?.id ?? -1
            frameRate = defaultMode?.supports(30) == true ? 30 : defaultMode?.frameRates.last ?? 30
            await engine.startSession()
            UIApplication.shared.isIdleTimerDisabled = true
            connected = true
            clockTask = Task { [weak self] in
                while !Task.isCancelled {
                    do { try await Task.sleep(for: .seconds(60)) }
                    catch { return }
                    guard let self, self.connected else { return }
                    do {
                        let sample = try await NTPClock.synchronize()
                        try Task.checkCancellation()
                        await self.engine.setClock(sample)
                        self.describeClock(sample)
                    } catch is CancellationError {
                        return
                    } catch {
                        self.clockStatus = "NTP refresh failed; using last anchor in holdover. \(error.localizedDescription)"
                    }
                }
            }
            status = "Camera active; connecting to LinkHub. Automatic screen locking is disabled."
            heartbeatTask = Task { [weak self] in
                while !Task.isCancelled {
                    guard let self, self.connected else { return }
                    await self.heartbeat()
                    do { try await Task.sleep(for: .milliseconds(1500)) }
                    catch { return }
                }
            }
            kickUploads()
        } catch {
            self.error = error.localizedDescription
            clockStatus = "NTP/camera connection was not established."
            client = nil
            await engine.stopSession()
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }

    func applySettings() async {
        guard connected, !settingsLocked else { return }
        busy = true
        defer { busy = false }
        do {
            modes = try await engine.configure(lensID: lensID, modeID: modeID, rate: frameRate)
            let reciprocal: Double?
            if shutter.trimmingCharacters(in: .whitespaces).isEmpty { reciprocal = nil }
            else {
                guard let value = Double(shutter) else {
                    throw CameraError.invalidRecording("Enter a shutter denominator such as 1000, or leave it blank for auto exposure.")
                }
                reciprocal = value
            }
            try await engine.setShutter(reciprocal: reciprocal)
            error = nil
            status = "Capture settings applied."
        } catch { self.error = error.localizedDescription }
    }

    func changeLens() async {
        guard connected, !settingsLocked else { return }
        busy = true
        defer { busy = false }
        do {
            modes = try await engine.configure(lensID: lensID, modeID: nil, rate: nil)
            let selected = modes.first { $0.width == 1920 && $0.height == 1080 && $0.supports(30) } ?? modes.first
            modeID = selected?.id ?? -1
            frameRate = selected?.supports(30) == true ? 30 : selected?.frameRates.last ?? 30
        } catch { self.error = error.localizedDescription }
    }

    func disconnect() async {
        guard !busy else { return }
        busy = true
        defer { busy = false }
        connected = false
        clockTask?.cancel()
        await clockTask?.value
        clockTask = nil
        heartbeatTask?.cancel()
        await heartbeatTask?.value
        heartbeatTask = nil
        if recording != nil {
            finishing = true
            engine.stopRecording()
        }
        await engine.stopSession()
        UIApplication.shared.isIdleTimerDisabled = false
        if let client {
            do { try await client.disconnect(deviceID: deviceID) }
            catch { self.error = "Camera stopped locally, but unregistering failed: \(error.localizedDescription)" }
        }
        status = "Disconnected. Buffered uploads continue while this app stays foregrounded, then are deleted from this iPhone."
    }

    func sceneChanged(_ phase: ScenePhase) {
        if phase == .background && connected {
            UIApplication.shared.isIdleTimerDisabled = false
            engine.stopRecording()
            error = "App backgrounded. Camera is being disconnected; reconnect when you return."
            Task {
                while busy {
                    do { try await Task.sleep(for: .milliseconds(100)) }
                    catch { return }
                }
                await disconnect()
            }
        }
    }

    private func heartbeat() async {
        guard let client else { return }
        do {
            let capture = try await engine.snapshot()
            let response = try await client.heartbeat(deviceID: deviceID, body: CameraHeartbeat(
                label: String(label.prefix(40)), recording: recording?.id, capture: capture
            ))
            guard connected, !Task.isCancelled else { return }
            if let recording, response.active?.id != recording.id {
                if !finishing {
                    finishing = true
                    engine.stopRecording()
                    status = "Finalizing local video and uploading the last segments."
                }
            } else if recording == nil, !finishing, !busy, let active = response.active,
                      !rejectedExperiments.contains(active.id) {
                guard let value = Double(bitrate), value.isFinite, (1...500).contains(value) else {
                    throw CameraError.invalidRecording("Bitrate must be between 1 and 500 megabits per second.")
                }
                let values = try root.resourceValues(forKeys: [.volumeAvailableCapacityForImportantUsageKey])
                if let available = values.volumeAvailableCapacityForImportantUsage, available < 500_000_000 {
                    throw CameraError.invalidRecording("Less than 500 MB of storage remains. Free space before recording.")
                }
                let info = RecordingInfo(deviceID: deviceID, experiment: active, server: client.baseURL)
                do {
                    try await engine.startRecording(
                        info: info, root: root, codec: codec == "hevc" ? .hevc : .h264,
                        bitrate: Int(value * 1_000_000)
                    )
                } catch {
                    rejectedExperiments.insert(active.id)
                    throw error
                }
                recording = active
                recordingID = info.id
                status = "Recording \(active.name) and uploading to LinkHub with temporary buffering."
            } else if recording == nil, !finishing {
                status = "Ready; waiting for an experiment. Automatic screen locking is disabled."
            }
        } catch {
            self.error = "Camera/LinkHub: \(error.localizedDescription)"
        }
    }

    private func handle(_ event: CaptureEvent) {
        switch event {
        case .segmentSaved:
            refreshUploads()
            kickUploads()
        case .recordingFinished(let id, let failure):
            guard recordingID == id else { return }
            if let failure {
                error = failure
                if let recording { rejectedExperiments.insert(recording.id) }
            }
            recording = nil
            recordingID = nil
            finishing = false
            refreshUploads()
        case .statistics(let rate, let dropped):
            measuredRate = rate
            droppedFrames = dropped
        case .audioDropped(let count):
            droppedAudioBuffers = count
        case .interrupted(let detail):
            error = detail
            if recording != nil { finishing = true }
            Task {
                while busy {
                    do { try await Task.sleep(for: .milliseconds(100)) }
                    catch { return }
                }
                await disconnect()
            }
        }
    }

    @discardableResult
    private func refreshUploads() -> Bool {
        do {
            buffered = try RecordingSpool.uploadQueue(in: root)
            pendingChunks = buffered.reduce(0) { $0 + $1.pending.count }
            return true
        } catch {
            self.error = "Upload buffer cleanup/read failed: \(error.localizedDescription)"
            return false
        }
    }

    private func kickUploads() {
        guard uploadTask == nil, let client else { return }
        uploadTask = Task { [weak self] in
            guard let self else { return }
            defer { self.uploadTask = nil }
            while !Task.isCancelled {
                guard self.refreshUploads() else { return }
                guard let item = self.buffered.reversed().first(where: {
                    $0.info.server == client.baseURL && !$0.pending.isEmpty && !self.blockedUploads.contains($0.id)
                }), let chunk = item.pending.first else { return }
                do {
                    try await client.upload(recording: item, chunk: chunk)
                    try item.acknowledge(chunk.sequence)
                    if chunk.final {
                        do { try await client.sendUploadDiagnostics(recording: item) }
                        catch {
                            self.error = "Video uploaded, but upload diagnostics could not be journaled: \(error.localizedDescription)"
                        }
                    }
                } catch CameraError.server(let code, let detail) where (400..<500).contains(code) && code != 408 && code != 429 {
                    self.blockedUploads.insert(item.id)
                    self.error = "Upload rejected (HTTP \(code)): \(detail). Temporary video buffer retained; reconnect to retry."
                } catch {
                    let retryable: Bool
                    switch error {
                    case CameraError.server:
                        retryable = true
                    case let network as URLError:
                        if network.code == .cancelled { return }
                        retryable = true
                    default:
                        retryable = false
                    }
                    if retryable {
                        self.error = "Upload failed; retrying from the temporary video buffer: \(error.localizedDescription)"
                        do { try await Task.sleep(for: .seconds(2)) }
                        catch { return }
                    } else {
                        self.blockedUploads.insert(item.id)
                        self.error = "Recording storage/upload failed: \(error.localizedDescription). Temporary video buffer retained."
                    }
                }
            }
        }
    }

    private func updateThermalWarning() {
        switch ProcessInfo.processInfo.thermalState {
        case .serious, .critical:
            thermalWarning = "iPhone is hot. Capture may drop frames or be interrupted; reduce frame rate or improve cooling."
        case .fair:
            thermalWarning = "iPhone is warming up."
        default:
            thermalWarning = nil
        }
    }

    private func describeClock(_ sample: NTPClockSample) {
        clockStatus = String(
            format: "NTP: %@, stratum %d; round trip %.2f milliseconds; initial error estimate %.2f milliseconds (not a guarantee).",
            sample.server, Int(sample.stratum), sample.roundTripSeconds * 1000, sample.rootDistanceSeconds * 1000
        )
    }
}
