import Foundation

private final class CameraNetworkDelegate: NSObject, URLSessionTaskDelegate, @unchecked Sendable {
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
        _ = try await perform(request)
    }

    private func perform(_ request: URLRequest) async throws -> Data {
        let (data, response) = try await session.data(for: request)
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
