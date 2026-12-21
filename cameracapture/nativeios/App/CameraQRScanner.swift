import SwiftUI
import VisionKit

struct CameraQRScanner: View {
    let accept: @MainActor (String) throws -> Void
    @Environment(\.dismiss) private var dismiss
    @State private var error: String?

    var body: some View {
        NavigationStack {
            QRScannerController(
                onPayload: { payload in
                    do {
                        try accept(payload)
                        dismiss()
                        return true
                    } catch {
                        self.error = error.localizedDescription
                        return false
                    }
                },
                onError: { error = $0 }
            )
            .safeAreaInset(edge: .bottom) {
                VStack(spacing: 8) {
                    Text("Scan the camera QR code in LinkHub's desktop camera dialog.")
                    if let error { Text(error).foregroundStyle(.red) }
                    Text("Scanning fills in the native HTTP address. Tap Connect afterwards; use only trusted local Wi-Fi.")
                        .font(.caption)
                }
                .padding()
                .frame(maxWidth: .infinity)
                .background(.regularMaterial)
            }
            .navigationTitle("Scan LinkHub QR")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
            }
        }
    }
}

private struct QRScannerController: UIViewControllerRepresentable {
    let onPayload: @MainActor (String) -> Bool
    let onError: @MainActor (String) -> Void

    func makeCoordinator() -> Coordinator { Coordinator(onPayload: onPayload, onError: onError) }

    func makeUIViewController(context: Context) -> DataScannerViewController {
        let scanner = DataScannerViewController(
            recognizedDataTypes: [.barcode(symbologies: [.qr])],
            qualityLevel: .balanced,
            recognizesMultipleItems: false,
            isHighFrameRateTrackingEnabled: false,
            isPinchToZoomEnabled: true,
            isGuidanceEnabled: true,
            isHighlightingEnabled: true
        )
        scanner.delegate = context.coordinator
        do { try scanner.startScanning() }
        catch {
            let detail = error.localizedDescription
            DispatchQueue.main.async { onError("Could not start QR scanning: \(detail)") }
        }
        return scanner
    }

    func updateUIViewController(_ uiViewController: DataScannerViewController, context: Context) {}

    static func dismantleUIViewController(_ scanner: DataScannerViewController, coordinator: Coordinator) {
        scanner.stopScanning()
        scanner.delegate = nil
    }

    @MainActor
    final class Coordinator: NSObject, DataScannerViewControllerDelegate {
        private let onPayload: (String) -> Bool
        private let onError: (String) -> Void
        private var accepted = false

        init(onPayload: @escaping (String) -> Bool, onError: @escaping (String) -> Void) {
            self.onPayload = onPayload
            self.onError = onError
        }

        func dataScanner(_ dataScanner: DataScannerViewController, didAdd addedItems: [RecognizedItem], allItems: [RecognizedItem]) {
            for item in addedItems {
                if consume(item, scanner: dataScanner) { return }
            }
        }

        func dataScanner(_ dataScanner: DataScannerViewController, didTapOn item: RecognizedItem) {
            _ = consume(item, scanner: dataScanner)
        }

        private func consume(_ item: RecognizedItem, scanner: DataScannerViewController) -> Bool {
            guard !accepted else { return true }
            guard case .barcode(let barcode) = item, let payload = barcode.payloadStringValue else { return false }
            accepted = onPayload(payload)
            if accepted { scanner.stopScanning() }
            return accepted
        }

        func dataScanner(_ dataScanner: DataScannerViewController, becameUnavailableWithError error: DataScannerViewController.ScanningUnavailable) {
            dataScanner.stopScanning()
            switch error {
            case .unsupported:
                onError("QR scanning is unsupported on this device. Cancel and enter the URL manually.")
            case .cameraRestricted:
                onError("Camera access is restricted. Cancel and check iPhone Settings.")
            @unknown default:
                onError("QR scanning became unavailable: \(error.localizedDescription)")
            }
        }
    }
}
