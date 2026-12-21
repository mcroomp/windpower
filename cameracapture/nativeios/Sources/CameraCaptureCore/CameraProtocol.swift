import CoreMedia
import Foundation
import Network

public struct Experiment: Codable, Equatable, Sendable {
    public let id: UUID
    public let name: String

    public init(id: UUID, name: String) {
        self.id = id
        self.name = name
    }
}

public struct HeartbeatResponse: Decodable, Sendable {
    public let active: Experiment?
}

public struct CaptureDetails: Encodable, Sendable {
    public let width: Int
    public let height: Int
    public let frameRate: Double
    public let preview: String?

    public init(width: Int, height: Int, frameRate: Double, preview: String?) {
        self.width = width
        self.height = height
        self.frameRate = frameRate
        self.preview = preview
    }

    enum CodingKeys: String, CodingKey {
        case width, height, preview
        case frameRate = "frame_rate"
    }
}

public struct CameraHeartbeat: Encodable, Sendable {
    public let label: String
    public let recording: UUID?
    public let capture: CaptureDetails

    public init(label: String, recording: UUID?, capture: CaptureDetails) {
        self.label = label
        self.recording = recording
        self.capture = capture
    }

    public func encode(to encoder: any Encoder) throws {
        var container = encoder.container(keyedBy: CodingKeys.self)
        try container.encode(label, forKey: .label)
        try container.encode(recording, forKey: .recording)
        try container.encode(capture, forKey: .capture)
    }

    enum CodingKeys: String, CodingKey {
        case label, recording, capture
    }
}

public enum CameraError: LocalizedError {
    case invalidServerURL
    case invalidFrameRate
    case invalidRecording(String)
    case server(Int, String)

    public var errorDescription: String? {
        switch self {
        case .invalidServerURL:
            "Enter a local HTTP LinkHub URL, or scan its camera QR with native HTTP connection details."
        case .invalidFrameRate:
            "The selected frame rate is not supported by this capture format."
        case .invalidRecording(let detail):
            "Recording storage error: \(detail)"
        case .server(let status, let detail):
            "LinkHub returned HTTP \(status): \(detail)"
        }
    }
}

public enum CameraServer {
    public static func baseURL(_ value: String) throws -> URL {
        guard var parts = URLComponents(string: value.trimmingCharacters(in: .whitespacesAndNewlines)),
              parts.scheme?.lowercased() == "http",
              let host = parts.host, isLocalHost(host),
              parts.user == nil, parts.password == nil,
              parts.query == nil, parts.fragment == nil,
              ["", "/", "/camera", "/camera/"].contains(parts.path) else {
            throw CameraError.invalidServerURL
        }
        parts.path = ""
        guard let url = parts.url else { throw CameraError.invalidServerURL }
        return url
    }

    private static func isLocalHost(_ value: String) -> Bool {
        let host = value.lowercased().trimmingCharacters(in: CharacterSet(charactersIn: "[]"))
        if let address = IPv4Address(host) {
            let bytes = Array(address.rawValue)
            return bytes[0] == 10 || bytes[0] == 127
                || (bytes[0] == 172 && (16...31).contains(bytes[1]))
                || (bytes[0] == 192 && bytes[1] == 168)
                || (bytes[0] == 169 && bytes[1] == 254)
        }
        if let address = IPv6Address(host) {
            let bytes = Array(address.rawValue)
            return address == IPv6Address("::1")
                || bytes[0] & 0xfe == 0xfc
                || (bytes[0] == 0xfe && bytes[1] & 0xc0 == 0x80)
        }
        return !host.isEmpty && ((!host.contains(".") && !host.contains(":")) || host.hasSuffix(".local"))
    }

    public static func uploadURL(base: URL, experiment: UUID, stream: String, sequence: Int, final: Bool) -> URL {
        let path = base.appendingPathComponent("v1/experiment/\(experiment.uuidString.lowercased())/video/\(stream)")
        var parts = URLComponents(url: path, resolvingAgainstBaseURL: false)!
        parts.queryItems = [
            URLQueryItem(name: "seq", value: String(sequence)),
            URLQueryItem(name: "final", value: String(final)),
        ]
        return parts.url!
    }
}

public struct ScannedCameraPairing: Equatable, Sendable {
    public let server: URL

    public init(payload: String) throws {
        guard let parts = URLComponents(string: payload.trimmingCharacters(in: .whitespacesAndNewlines)) else {
            throw CameraError.invalidServerURL
        }
        if parts.scheme?.lowercased() == "https" {
            guard parts.user == nil, parts.password == nil, parts.fragment == nil,
                  parts.path == "/camera",
                  let items = parts.queryItems, items.count == 1,
                  items[0].name == "native_http", let native = items[0].value else {
                throw CameraError.invalidServerURL
            }
            server = try CameraServer.baseURL(native)
            guard parts.host?.lowercased() == URLComponents(url: server, resolvingAgainstBaseURL: false)?.host?.lowercased() else {
                throw CameraError.invalidServerURL
            }
        } else {
            server = try CameraServer.baseURL(payload)
        }
    }
}

public struct FrameRateRange: Codable, Hashable, Sendable {
    public let minimum: Double
    public let maximum: Double

    public init(minimum: Double, maximum: Double) {
        self.minimum = minimum
        self.maximum = maximum
    }

    public func contains(_ rate: Double) -> Bool {
        rate.isFinite && rate > 0 && rate >= minimum && rate <= maximum
    }
}

public func captureFrameDuration(for rate: Double, minimum: CMTime, maximum: CMTime) throws -> CMTime {
    guard rate.isFinite, rate > 0, minimum.isNumeric, maximum.isNumeric,
          minimum > .zero, maximum >= minimum else {
        throw CameraError.invalidFrameRate
    }
    let minimumRate = 1 / maximum.seconds
    let maximumRate = 1 / minimum.seconds
    guard rate >= minimumRate, rate <= maximumRate else { throw CameraError.invalidFrameRate }
    if rate == maximumRate { return minimum }
    if rate == minimumRate { return maximum }
    // Rounding must never put the duration outside the camera's exact rational limits.
    let duration = CMTime(seconds: 1 / rate, preferredTimescale: 1_000_000_000)
    return min(max(duration, minimum), maximum)
}

public struct CaptureMode: Identifiable, Hashable, Sendable {
    public let id: Int
    public let width: Int
    public let height: Int
    public let ranges: [FrameRateRange]

    public init(id: Int, width: Int, height: Int, ranges: [FrameRateRange]) {
        self.id = id
        self.width = width
        self.height = height
        self.ranges = ranges
    }

    public var frameRates: [Double] {
        let candidates: [Double] = [15, 24, 25, 30, 50, 60, 100, 120, 200, 240]
            + ranges.flatMap { [$0.minimum, $0.maximum] }
        return Array(Set(candidates.filter { supports($0) })).sorted()
    }

    public func supports(_ rate: Double) -> Bool {
        ranges.contains { $0.contains(rate) }
    }
}
