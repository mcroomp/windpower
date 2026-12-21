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
    @State private var showingSettings = false

    var body: some View {
        GeometryReader { geometry in
            ZStack {
                Color.black.ignoresSafeArea()
                if model.connected {
                    CameraPreview(session: model.engine.session)
                        .ignoresSafeArea()
                        .accessibilityLabel("Live camera preview")
                } else {
                    LinearGradient(
                        colors: [Color.cyan.opacity(0.18), .black],
                        startPoint: .topLeading, endPoint: .bottomTrailing
                    ).ignoresSafeArea()
                }
                VStack(spacing: 0) {
                    HStack {
                        VStack(alignment: .leading, spacing: 4) {
                            Text("LinkHub Capture").font(.headline)
                            Label(
                                model.recording != nil ? "Recording" : model.finishing ? "Finishing" : model.connected ? "Camera ready" : "Not connected",
                                systemImage: model.recording != nil ? "record.circle.fill" : model.connected ? "checkmark.circle.fill" : "link"
                            )
                            .font(.subheadline)
                            .foregroundStyle(model.recording != nil ? .red : model.connected ? .cyan : .secondary)
                        }
                        Spacer()
                        Button { showingSettings = true } label: {
                            Image(systemName: "slider.horizontal.3")
                                .font(.title3)
                                .frame(width: 48, height: 48)
                                .background(.ultraThinMaterial, in: Circle())
                        }
                        .accessibilityLabel("Connection and camera settings")
                    }
                    .padding()
                    .background(LinearGradient(colors: [.black.opacity(0.85), .clear], startPoint: .top, endPoint: .bottom))

                    Spacer(minLength: 12)
                    if !model.connected {
                        VStack(spacing: 16) {
                            Image(systemName: "camera.viewfinder")
                                .font(.system(size: 56, weight: .light))
                                .foregroundStyle(.cyan)
                                .accessibilityHidden(true)
                            Text("Your experiment.\nEvery frame.")
                                .font(.largeTitle.bold())
                                .multilineTextAlignment(.center)
                            Text("Connect to LinkHub to preview the camera.\nExperiments start and stop recording automatically.")
                                .font(.subheadline)
                                .foregroundStyle(.secondary)
                                .multilineTextAlignment(.center)
                        }
                        .padding(.horizontal)
                        Spacer(minLength: 12)
                    }

                    ScrollView {
                        VStack(alignment: .leading, spacing: 14) {
                            if let experiment = model.recording {
                                Text(experiment.name).font(.title2.bold())
                            } else {
                                Text(model.finishing ? "Sending the final frames" : model.connected ? "Waiting for an experiment" : "Ready when you are")
                                    .font(.title3.bold())
                            }
                            if model.connected {
                                ViewThatFits(in: .horizontal) {
                                    HStack(spacing: 16) { captureSummary }
                                    VStack(alignment: .leading, spacing: 8) { captureSummary }
                                }
                                .font(.subheadline.monospacedDigit())
                                .foregroundStyle(.secondary)
                            }
                            Label(
                                model.pendingChunks == 0 ? "No uploads waiting" : "\(model.pendingChunks) segments waiting to upload",
                                systemImage: model.pendingChunks == 0 ? "checkmark.icloud" : "arrow.up.icloud"
                            ).font(.subheadline)
                            Text("Video is buffered only until LinkHub acknowledges the final upload, then deleted from this iPhone.")
                                .font(.caption).foregroundStyle(.secondary)
                            if let error = model.error {
                                Label(error, systemImage: "exclamationmark.triangle.fill")
                                    .font(.subheadline).foregroundStyle(.orange).textSelection(.enabled)
                            }
                            if let warning = model.thermalWarning {
                                Label(warning, systemImage: "thermometer.sun")
                                    .font(.caption).foregroundStyle(.orange)
                            }
                            Button {
                                if !model.connected && model.serverURL.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty {
                                    showingSettings = true
                                } else {
                                    Task {
                                        if model.connected { await model.disconnect() }
                                        else { await model.connect() }
                                    }
                                }
                            } label: {
                                HStack {
                                    Spacer()
                                    if model.busy { ProgressView().tint(.black) }
                                    Text(model.busy ? "Please wait..." : model.connected ? "Disconnect camera" : model.serverURL.isEmpty ? "Set up LinkHub" : "Connect camera")
                                        .font(.headline)
                                    Spacer()
                                }.padding(.vertical, 8)
                            }
                            .buttonStyle(.borderedProminent)
                            .tint(model.connected ? Color.white.opacity(0.18) : .cyan)
                            .foregroundStyle(model.connected ? .white : .black)
                            .disabled(model.busy || model.finishing)
                        }
                        .padding(20)
                    }
                    .scrollBounceBehavior(.basedOnSize)
                    .frame(maxHeight: geometry.size.height * (model.connected ? 0.48 : 0.45))
                    .fixedSize(horizontal: false, vertical: true)
                    .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 28))
                    .padding([.horizontal, .bottom])
                }
            }
        }
        .preferredColorScheme(.dark)
        .tint(.cyan)
        .sheet(isPresented: $showingSettings) { CameraSettingsView(model: model) }
    }

    @ViewBuilder private var captureSummary: some View {
        Label(String(format: "%.1f FPS", model.measuredRate), systemImage: "speedometer")
        if let mode = model.selectedMode {
            Text("\(mode.width) x \(mode.height)")
        }
        Label("Audio on", systemImage: "mic.fill")
    }
}

private struct CameraSettingsView: View {
    @ObservedObject var model: CameraModel
    @Environment(\.dismiss) private var dismiss
    @State private var showingScanner = false

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    Button {
                        Task { showingScanner = await model.prepareQRScanning() }
                    } label: {
                        Label("Scan LinkHub QR code", systemImage: "qrcode.viewfinder")
                            .font(.headline).padding(.vertical, 6)
                    }
                    TextField("http://computer.local:8080", text: $model.serverURL)
                        .keyboardType(.URL).textInputAutocapitalization(.never).autocorrectionDisabled()
                        .accessibilityLabel("LinkHub server address")
                    TextField("Phone label", text: $model.label)
                } header: {
                    Text("Connection")
                } footer: {
                    Text("Use trusted local Wi-Fi. Native capture sends video and audio over unencrypted HTTP. Disconnect to change pairing.")
                }
                .disabled(model.connected || model.busy || model.finishing)

                Section("Camera") {
                    Picker("Lens", selection: $model.lensID) {
                        ForEach(model.lenses) { Text($0.name).tag($0.id) }
                    }.onChange(of: model.lensID) { _, _ in Task { await model.changeLens() } }
                    if !model.modes.isEmpty {
                        Picker("Resolution / format", selection: $model.modeID) {
                            ForEach(model.modes) { mode in
                                Text("\(mode.width) x \(mode.height) / \(rateText(mode.frameRates.last ?? 0)) FPS [\(mode.id)]")
                                    .tag(mode.id)
                            }
                        }
                        .onChange(of: model.modeID) { _, _ in
                            if let mode = model.selectedMode, !mode.supports(model.frameRate) {
                                model.frameRate = mode.frameRates.last ?? 30
                            }
                        }
                        Picker("Frame rate", selection: $model.frameRate) {
                            ForEach(model.selectedMode?.frameRates ?? [], id: \.self) { rate in
                                Text("\(rateText(rate)) FPS").tag(rate)
                            }
                        }
                    } else {
                        Text("Connect the camera to discover its supported formats.")
                            .font(.caption).foregroundStyle(.secondary)
                    }
                    Picker("Codec", selection: $model.codec) {
                        Text("HEVC").tag("hevc")
                        Text("H.264").tag("h264")
                    }
                    LabeledContent("Bitrate (megabits/second)") {
                        TextField("50", text: $model.bitrate)
                            .keyboardType(.decimalPad).multilineTextAlignment(.trailing)
                            .accessibilityLabel("Bitrate in megabits per second")
                    }
                    LabeledContent("Shutter (1 / seconds)") {
                        TextField("Auto", text: $model.shutter)
                            .keyboardType(.decimalPad).multilineTextAlignment(.trailing)
                            .accessibilityLabel("Shutter denominator, blank for automatic exposure")
                    }
                    Text("SDR capture. HEVC saves bandwidth. Short shutter durations need bright light; manual shutter keeps the current ISO.")
                        .font(.caption).foregroundStyle(.secondary)
                    Button("Apply camera settings") { Task { await model.applySettings() } }
                        .disabled(!model.connected)
                }.disabled(model.settingsLocked)

                Section("Status & diagnostics") {
                    Text(model.status)
                    Text(model.clockStatus).font(.caption).textSelection(.enabled)
                    LabeledContent("Dropped video frames", value: "\(model.droppedFrames)")
                    LabeledContent("Dropped audio buffers", value: "\(model.droppedAudioBuffers)")
                    if let error = model.error {
                        Text(error).foregroundStyle(.orange).textSelection(.enabled)
                    }
                    Text("Keep the app in the foreground. Automatic screen locking is disabled while connected. Recordings are controlled by LinkHub experiments.")
                        .font(.caption).foregroundStyle(.secondary)
                }
            }
            .navigationTitle("Capture settings")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
            .scrollDismissesKeyboard(.interactively)
            .sheet(isPresented: $showingScanner) {
                CameraQRScanner { payload in try model.acceptScannedQR(payload) }
            }
        }
        .preferredColorScheme(.dark)
        .tint(.cyan)
    }

    private func rateText(_ value: Double) -> String {
        value.rounded() == value ? String(Int(value)) : String(format: "%.2f", value)
    }
}
