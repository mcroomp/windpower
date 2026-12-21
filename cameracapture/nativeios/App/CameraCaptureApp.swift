import AVFoundation
import CameraCaptureCore
import SwiftUI

@main
struct CameraCaptureApp: App {
    @StateObject private var model = CameraModel()
    @Environment(\.scenePhase) private var scenePhase

    var body: some Scene {
        WindowGroup {
            CameraView(model: model)
                .onChange(of: scenePhase) { _, phase in model.sceneChanged(phase) }
        }
    }
}

private struct CameraPreview: UIViewRepresentable {
    let session: AVCaptureSession

    class PreviewView: UIView {
        override class var layerClass: AnyClass { AVCaptureVideoPreviewLayer.self }
        var previewLayer: AVCaptureVideoPreviewLayer { layer as! AVCaptureVideoPreviewLayer }
    }

    func makeUIView(context: Context) -> PreviewView {
        let view = PreviewView()
        view.previewLayer.session = session
        view.previewLayer.videoGravity = .resizeAspect
        if let connection = view.previewLayer.connection, connection.isVideoRotationAngleSupported(0) {
            connection.videoRotationAngle = 0
        }
        return view
    }

    func updateUIView(_ uiView: PreviewView, context: Context) {}
}

private struct CameraView: View {
    @ObservedObject var model: CameraModel
    @State private var showingScanner = false

    var body: some View {
        NavigationStack {
            Form {
                Section("LinkHub pairing") {
                    Button {
                        Task { showingScanner = await model.prepareQRScanning() }
                    } label: {
                        Label("Scan LinkHub QR", systemImage: "qrcode.viewfinder")
                    }
                    TextField("http://computer.local:8080", text: $model.serverURL)
                        .keyboardType(.URL).textInputAutocapitalization(.never).autocorrectionDisabled()
                    TextField("Phone label", text: $model.label)
                    Text("Native capture uses unencrypted HTTP on trusted local Wi-Fi. Scan LinkHub's camera QR or enter its HTTP address. No certificate pairing is needed.")
                        .font(.caption)
                }.disabled(model.connected || model.busy || model.finishing)

                Section {
                    if model.connected {
                        CameraPreview(session: model.engine.session)
                            .frame(height: 220).listRowBackground(Color.black)
                    }
                    Text(model.status)
                    Text(model.clockStatus).font(.caption).textSelection(.enabled)
                    if let experiment = model.recording {
                        Label(experiment.name, systemImage: "record.circle.fill").foregroundStyle(.red)
                    }
                    Text(String(format: "%.2f delivered frames per second; %d dropped frames", model.measuredRate, model.droppedFrames))
                        .font(.caption).monospacedDigit()
                    Text("\(model.pendingChunks) upload segments pending. Originals stay on this iPhone.")
                        .font(.caption)
                    Text("Microphone audio is included in experiment recordings.").font(.caption)
                    if model.droppedAudioBuffers > 0 {
                        Text("\(model.droppedAudioBuffers) audio buffers dropped; recording may contain gaps.")
                            .foregroundStyle(.orange).font(.caption)
                    }
                    if let error = model.error { Text(error).foregroundStyle(.red).textSelection(.enabled) }
                    if let warning = model.thermalWarning { Text(warning).foregroundStyle(.orange) }
                    Button(model.connected ? "Disconnect camera" : "Connect and keep screen awake") {
                        Task {
                            if model.connected { await model.disconnect() }
                            else { await model.connect() }
                        }
                    }.disabled(model.busy || model.finishing)
                }

                Section("Capture settings (SDR)") {
                    Picker("Lens", selection: $model.lensID) {
                        ForEach(model.lenses) { Text($0.name).tag($0.id) }
                    }.onChange(of: model.lensID) { _, _ in Task { await model.changeLens() } }
                    if !model.modes.isEmpty {
                        Picker("Native format", selection: $model.modeID) {
                            ForEach(model.modes) { mode in
                                Text("\(mode.width) x \(mode.height), up to \(rateText(mode.frameRates.last ?? 0)) fps [\(mode.id)]")
                                    .tag(mode.id)
                            }
                        }.onChange(of: model.modeID) { _, _ in
                            if let mode = model.selectedMode, !mode.supports(model.frameRate) {
                                model.frameRate = mode.frameRates.last ?? 30
                            }
                        }
                        Picker("Frame rate", selection: $model.frameRate) {
                            ForEach(model.selectedMode?.frameRates ?? [], id: \.self) { rate in
                                Text("\(rateText(rate)) frames per second").tag(rate)
                            }
                        }
                    }
                    Picker("Codec", selection: $model.codec) {
                        Text("HEVC (recommended)").tag("hevc")
                        Text("H.264").tag("h264")
                    }
                    TextField("Bitrate, megabits per second", text: $model.bitrate).keyboardType(.decimalPad)
                    TextField("Shutter 1 / value (blank = auto)", text: $model.shutter).keyboardType(.decimalPad)
                    Text("Short shutter durations need bright light. Manual shutter retains the current ISO. Format support does not guarantee sustained encoder performance.")
                        .font(.caption)
                    Button("Apply capture settings") { Task { await model.applySettings() } }
                        .disabled(!model.connected)
                }.disabled(model.settingsLocked)

                Section("Local recordings") {
                    if model.saved.isEmpty { Text("No recordings yet.") }
                    ForEach(model.saved) { recording in
                        VStack(alignment: .leading, spacing: 6) {
                            Text(recording.info.experiment.name)
                            Text(recording.info.createdAt.formatted()).font(.caption)
                            Text(recording.completed
                                 ? "\(recording.acknowledged)/\(recording.chunks.count) segments acknowledged"
                                 : "Active or interrupted recording; not finalized")
                                .font(.caption)
                            if recording.completed {
                                ShareLink(item: recording.movieURL) { Label("Export original MP4", systemImage: "square.and.arrow.up") }
                                ShareLink(item: recording.directory.appendingPathComponent("timing.json")) {
                                    Label("Export UTC timing metadata", systemImage: "clock")
                                }
                            }
                        }
                    }
                    Text("Recordings are also available in Files > On My iPhone > LinkHub Capture. They are never deleted automatically.")
                        .font(.caption)
                }
            }
            .navigationTitle("LinkHub Capture")
            .scrollDismissesKeyboard(.interactively)
            .sheet(isPresented: $showingScanner) {
                CameraQRScanner { payload in try model.acceptScannedQR(payload) }
            }
        }
    }

    private func rateText(_ value: Double) -> String {
        value.rounded() == value ? String(Int(value)) : String(format: "%.2f", value)
    }
}
