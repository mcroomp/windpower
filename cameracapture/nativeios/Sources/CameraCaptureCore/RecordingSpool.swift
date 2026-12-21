import Foundation

public struct RecordingInfo: Codable, Identifiable, Sendable {
    public let id: String
    public let experiment: Experiment
    public let server: URL
    public let createdAt: Date

    public init(deviceID: String, experiment: Experiment, server: URL) {
        id = "\(deviceID)-\(UUID().uuidString.replacingOccurrences(of: "-", with: "").prefix(8).lowercased())"
        self.experiment = experiment
        self.server = server
        createdAt = Date()
    }
}

public struct UploadChunk: Codable, Equatable, Sendable {
    public let sequence: Int
    public let offset: UInt64
    public let length: Int
    public let final: Bool
}

public struct SavedRecording: Identifiable, Sendable {
    public let info: RecordingInfo
    public let directory: URL
    public let chunks: [UploadChunk]
    public let acknowledged: Int
    public var id: String { info.id }
    public var movieURL: URL { directory.appendingPathComponent("video.mp4") }
    public var completed: Bool { chunks.last?.final == true }
    public var pending: [UploadChunk] { Array(chunks.dropFirst(acknowledged)) }

    public func data(for chunk: UploadChunk) throws -> Data {
        let handle = try FileHandle(forReadingFrom: movieURL)
        defer { try? handle.close() }
        try handle.seek(toOffset: chunk.offset)
        let data = try handle.read(upToCount: chunk.length) ?? Data()
        guard data.count == chunk.length else {
            throw CameraError.invalidRecording("Video is shorter than its persisted upload index.")
        }
        return data
    }

    public func acknowledge(_ sequence: Int) throws {
        let count = try Self.acknowledgedCount(in: directory)
        guard sequence == count else {
            throw CameraError.invalidRecording("Upload acknowledgement arrived out of order.")
        }
        try JSONEncoder().encode(count + 1).write(
            to: directory.appendingPathComponent("uploaded.json"), options: .atomic
        )
    }

    static func acknowledgedCount(in directory: URL) throws -> Int {
        let url = directory.appendingPathComponent("uploaded.json")
        guard FileManager.default.fileExists(atPath: url.path) else { return 0 }
        return try JSONDecoder().decode(Int.self, from: Data(contentsOf: url))
    }
}

// The capture engine owns each spool exclusively on its serial capture queue.
public final class RecordingSpool {
    public static let maximumUploadChunkBytes = 8 * 1024 * 1024
    public let info: RecordingInfo
    public let directory: URL
    private let handle: FileHandle
    private var chunks: [UploadChunk] = []
    private var offset: UInt64 = 0
    private var finished = false

    public init(root: URL, info: RecordingInfo) throws {
        self.info = info
        directory = root.appendingPathComponent(info.id, isDirectory: true)
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        try JSONEncoder().encode(info).write(to: directory.appendingPathComponent("recording.json"), options: .atomic)
        try Data().write(to: directory.appendingPathComponent("video.mp4"), options: .withoutOverwriting)
        handle = try FileHandle(forWritingTo: directory.appendingPathComponent("video.mp4"))
        try persistIndex()
    }

    deinit { try? handle.close() }

    public func append(_ data: Data, final: Bool = false) throws {
        guard !finished else { throw CameraError.invalidRecording("Recording is already finalized.") }
        guard final || !data.isEmpty else { throw CameraError.invalidRecording("Empty media segment.") }
        try handle.write(contentsOf: data)
        try handle.synchronize()
        let starts = data.isEmpty ? [0] : Array(stride(from: 0, to: data.count, by: Self.maximumUploadChunkBytes))
        for start in starts {
            let length = min(Self.maximumUploadChunkBytes, data.count - start)
            chunks.append(UploadChunk(
                sequence: chunks.count, offset: offset + UInt64(start),
                length: length, final: final && start == starts.last
            ))
        }
        offset += UInt64(data.count)
        finished = final
        try persistIndex()
    }

    private func persistIndex() throws {
        try JSONEncoder().encode(chunks).write(to: directory.appendingPathComponent("chunks.json"), options: .atomic)
    }

    public func saveClockMetadata(_ metadata: RecordingClockMetadata) throws {
        try JSONEncoder().encode(metadata).write(
            to: directory.appendingPathComponent("timing.json"), options: .atomic
        )
    }

    public static func uploadQueue(in root: URL) throws -> [SavedRecording] {
        try recordings(in: root).filter { recording in
            guard recording.completed, recording.pending.isEmpty else { return true }
            try FileManager.default.removeItem(at: recording.directory)
            return false
        }
    }

    public static func recordings(in root: URL) throws -> [SavedRecording] {
        guard FileManager.default.fileExists(atPath: root.path) else { return [] }
        return try FileManager.default.contentsOfDirectory(
            at: root, includingPropertiesForKeys: [.isDirectoryKey], options: [.skipsHiddenFiles]
        ).filter { try $0.resourceValues(forKeys: [.isDirectoryKey]).isDirectory == true }
            .map { directory in
                let info = try JSONDecoder().decode(
                    RecordingInfo.self, from: Data(contentsOf: directory.appendingPathComponent("recording.json"))
                )
                let chunks = try JSONDecoder().decode(
                    [UploadChunk].self, from: Data(contentsOf: directory.appendingPathComponent("chunks.json"))
                )
                let acknowledged = try SavedRecording.acknowledgedCount(in: directory)
                guard acknowledged >= 0, acknowledged <= chunks.count else {
                    throw CameraError.invalidRecording("Invalid persisted acknowledgement count.")
                }
                var expectedOffset: UInt64 = 0
                for (sequence, chunk) in chunks.enumerated() {
                    guard chunk.sequence == sequence, chunk.offset == expectedOffset, chunk.length >= 0,
                          !chunk.final || sequence == chunks.count - 1 else {
                        throw CameraError.invalidRecording("Invalid persisted segment index.")
                    }
                    expectedOffset += UInt64(chunk.length)
                }
                return SavedRecording(info: info, directory: directory, chunks: chunks, acknowledged: acknowledged)
            }.sorted { $0.info.createdAt > $1.info.createdAt }
    }
}
