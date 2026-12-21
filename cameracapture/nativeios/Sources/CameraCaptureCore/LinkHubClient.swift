import Foundation

private final class CameraNetworkDelegate: NSObject, URLSessionTaskDelegate, @unchecked Sendable {
    private let lock = NSLock()
    private var transactions: [UploadTransactionTiming] = []

    func urlSession(_ session: URLSession, task: URLSessionTask, didFinishCollecting metrics: URLSessionTaskMetrics) {
        lock.withLock {
            transactions = metrics.transactionMetrics.map(UploadTransactionTiming.init)
        }
    }

    func timings() -> [UploadTransactionTiming] {
        lock.withLock { transactions }
    }

    func urlSession(
        _ session: URLSession, task: URLSessionTask, willPerformHTTPRedirection response: HTTPURLResponse,
        newRequest request: URLRequest, completionHandler: @escaping (URLRequest?) -> Void
    ) {
        // Never send footage to a redirected endpoint.
        completionHandler(nil)
    }
}

public final class LinkHubClient: @unchecked Sendable {
    public let baseURL: URL
    private let session: URLSession
    private let diagnostics = UploadDiagnostics()

    public init(baseURL: URL) {
        self.baseURL = baseURL
        let configuration = URLSessionConfiguration.ephemeral
        configuration.timeoutIntervalForRequest = 8
        configuration.timeoutIntervalForResource = 180
        configuration.httpMaximumConnectionsPerHost = 3
        session = URLSession(configuration: configuration, delegate: CameraNetworkDelegate(), delegateQueue: nil)
    }

    deinit { session.invalidateAndCancel() }

    public func heartbeat(deviceID: String, body: CameraHeartbeat) async throws -> HeartbeatResponse {
        var request = URLRequest(url: baseURL.appendingPathComponent("v1/camera/\(deviceID)/heartbeat"))
        request.httpMethod = "POST"
        request.setValue("application/json", forHTTPHeaderField: "Content-Type")
        request.httpBody = try JSONEncoder().encode(body)
        return try JSONDecoder().decode(HeartbeatResponse.self, from: await perform(request))
    }

    public func disconnect(deviceID: String) async throws {
        var request = URLRequest(url: baseURL.appendingPathComponent("v1/camera/\(deviceID)"))
        request.httpMethod = "DELETE"
        _ = try await perform(request)
    }

    public func upload(recording: SavedRecording, chunk: UploadChunk) async throws {
        guard recording.info.server == baseURL else {
            throw CameraError.invalidRecording("This recording belongs to a different LinkHub server.")
        }
        var request = URLRequest(url: CameraServer.uploadURL(
            base: baseURL, experiment: recording.info.experiment.id,
            stream: recording.id, sequence: chunk.sequence, final: chunk.final
        ))
        request.httpMethod = "POST"
        request.setValue("video/mp4", forHTTPHeaderField: "Content-Type")
        request.timeoutInterval = chunk.final ? 150 : 30
        request.httpBody = try recording.data(for: chunk)
        let delegate = CameraNetworkDelegate()
        let wallTime = UInt64(Date().timeIntervalSince1970 * 1_000_000_000)
        let start = DispatchTime.now().uptimeNanoseconds
        var statusCode: Int?
        do {
            let (data, response) = try await session.data(for: request, delegate: delegate)
            statusCode = (response as? HTTPURLResponse)?.statusCode
            _ = try checkedResponse(data, response)
        } catch {
            await diagnostics.record(UploadAttempt(
                stream: recording.id, experimentID: recording.info.experiment.id,
                sequence: chunk.sequence, bytes: chunk.length, final: chunk.final,
                sourceWallTimeNs: wallTime, sourceMonotonicNs: start,
                elapsedSeconds: Double(DispatchTime.now().uptimeNanoseconds - start) / 1_000_000_000,
                statusCode: statusCode, error: error.localizedDescription, transactions: delegate.timings()
            ))
            throw error
        }
        await diagnostics.record(UploadAttempt(
            stream: recording.id, experimentID: recording.info.experiment.id,
            sequence: chunk.sequence, bytes: chunk.length, final: chunk.final,
            sourceWallTimeNs: wallTime, sourceMonotonicNs: start,
            elapsedSeconds: Double(DispatchTime.now().uptimeNanoseconds - start) / 1_000_000_000,
            statusCode: statusCode, error: nil, transactions: delegate.timings()
        ))
    }

    public func sendUploadDiagnostics(recording: SavedRecording) async throws {
        guard recording.info.server == baseURL, recording.completed,
              try SavedRecording.acknowledgedCount(in: recording.directory) == recording.chunks.count else {
            throw CameraError.invalidRecording("Upload diagnostics require an acknowledged final video fragment.")
        }
        struct Status: Decodable {
            let runID: UUID
            enum CodingKeys: String, CodingKey { case runID = "run_id" }
        }
        let status = try JSONDecoder().decode(
            Status.self, from: await perform(URLRequest(url: baseURL.appendingPathComponent("v1/status")))
        )
        let events = await diagnostics.events(for: recording.id, runID: status.runID)
        struct Batch: Encodable { let events: [UploadDiagnosticEvent] }
        struct Receipt: Decodable { let accepted: Int; let duplicates: Int }
        let encoder = JSONEncoder()
        encoder.keyEncodingStrategy = .convertToSnakeCase
        for start in stride(from: 0, to: events.count, by: 100) {
            let batch = Array(events[start..<min(start + 100, events.count)])
            var request = URLRequest(url: baseURL.appendingPathComponent("v1/diagnostics/events"))
            request.httpMethod = "POST"
            request.setValue("application/json", forHTTPHeaderField: "Content-Type")
            request.httpBody = try encoder.encode(Batch(events: batch))
            let receipt = try JSONDecoder().decode(Receipt.self, from: await perform(request))
            guard receipt.accepted + receipt.duplicates == batch.count else {
                throw CameraError.server(0, "LinkHub did not acknowledge every upload diagnostic.")
            }
        }
        await diagnostics.remove(recording.id)
    }

    private func perform(_ request: URLRequest) async throws -> Data {
        let (data, response) = try await session.data(for: request)
        return try checkedResponse(data, response)
    }

    private func checkedResponse(_ data: Data, _ response: URLResponse) throws -> Data {
        guard let response = response as? HTTPURLResponse else {
            throw CameraError.server(0, "The server did not return an HTTP response.")
        }
        guard (200..<300).contains(response.statusCode) else {
            struct Failure: Decodable { let message: String? }
            let detail: String
            if let failure = try? JSONDecoder().decode(Failure.self, from: data), let message = failure.message {
                detail = message
            } else {
                detail = String(decoding: data.prefix(512), as: UTF8.self)
            }
            throw CameraError.server(response.statusCode, detail)
        }
        return data
    }
}
