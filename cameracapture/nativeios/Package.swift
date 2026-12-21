// swift-tools-version: 6.0
import PackageDescription

let package = Package(
    name: "CameraCaptureCore",
    platforms: [.iOS(.v17), .macOS(.v14)],
    products: [.library(name: "CameraCaptureCore", targets: ["CameraCaptureCore"])],
    targets: [
        .target(name: "CameraCaptureCore"),
        .testTarget(name: "CameraCaptureCoreTests", dependencies: ["CameraCaptureCore"]),
    ]
)
