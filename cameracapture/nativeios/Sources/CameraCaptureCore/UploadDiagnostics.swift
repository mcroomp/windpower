import Foundation

struct UploadTransactionTiming: Encodable, Sendable {
    let dnsSeconds: Double?
    let connectSeconds: Double?
    let tlsSeconds: Double?
    let sendSeconds: Double?
    let acknowledgementWaitSeconds: Double?
    let responseSeconds: Double?
    let requestBodyBytesSent: Int64
    let reusedConnection: Bool
    let networkProtocol: String?
    let cellular: Bool

    init(_ metrics: URLSessionTaskTransactionMetrics) {
        dnsSeconds = Self.duration(metrics.domainLookupStartDate, metrics.domainLookupEndDate)
        connectSeconds = Self.duration(metrics.connectStartDate, metrics.connectEndDate)
        tlsSeconds = Self.duration(metrics.secureConnectionStartDate, metrics.secureConnectionEndDate)
        sendSeconds = Self.duration(metrics.requestStartDate, metrics.requestEndDate)
        acknowledgementWaitSeconds = Self.duration(metrics.requestEndDate, metrics.responseStartDate)
        responseSeconds = Self.duration(metrics.responseStartDate, metrics.responseEndDate)
        requestBodyBytesSent = metrics.countOfRequestBodyBytesSent
        reusedConnection = metrics.isReusedConnection
        networkProtocol = metrics.networkProtocolName
        cellular = metrics.isCellular
    }

    private static func duration(_ start: Date?, _ end: Date?) -> Double? {
        guard let start, let end, end >= start else { return nil }
        return end.timeIntervalSince(start)
    }
}

struct UploadAttempt: Encodable, Sendable {
    let stream: String
    let experimentID: UUID
    let sequence: Int
    let bytes: Int
    let final: Bool
    let sourceWallTimeNs: UInt64
    let sourceMonotonicNs: UInt64
    let elapsedSeconds: Double
    let statusCode: Int?
    let error: String?
    let transactions: [UploadTransactionTiming]
}

actor UploadDiagnostics {
    private let instance = UUID().uuidString.lowercased()
    private var attempts: [String: [UploadAttempt]] = [:]

    func record(_ attempt: UploadAttempt) {
        attempts[attempt.stream, default: []].append(attempt)
    }

    func events(for stream: String, runID: UUID) -> [UploadDiagnosticEvent] {
        (attempts[stream] ?? []).enumerated().map { index, attempt in
            UploadDiagnosticEvent(
                runID: runID, sourceInstance: "\(instance):\(stream)",
                sourceSequence: index + 1, attempt: attempt
            )
        }
    }

    func remove(_ stream: String) {
        attempts.removeValue(forKey: stream)
    }
}

struct UploadDiagnosticEvent: Encodable, Sendable {
    let schemaVersion = 2
    let runID: UUID
    let source = "cameracapture.ios"
    let sourceInstance: String
    let sourceSequence: Int
    let sourceWallTimeNs: UInt64
    let sourceMonotonicNs: UInt64
    let level: String
    let category = "camera.upload"
    let event = "camera.upload.chunk"
    let message: String
    let correlationID: UUID
    let fields: UploadAttempt

    init(runID: UUID, sourceInstance: String, sourceSequence: Int, attempt: UploadAttempt) {
        self.runID = runID
        self.sourceInstance = sourceInstance
        self.sourceSequence = sourceSequence
        sourceWallTimeNs = attempt.sourceWallTimeNs
        sourceMonotonicNs = attempt.sourceMonotonicNs
        level = attempt.error == nil ? "info" : "warning"
        message = attempt.error == nil ? "Video fragment upload acknowledged" : "Video fragment upload failed"
        correlationID = attempt.experimentID
        fields = attempt
    }
}
