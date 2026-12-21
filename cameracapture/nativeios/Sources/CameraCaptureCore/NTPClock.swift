import CoreMedia
import Foundation
import Network

public struct NTPClockSample: Codable, Sendable {
    public let server: String
    public let hostSeconds: Double
    public let utcSeconds: Double
    public let roundTripSeconds: Double
    public let rootDistanceSeconds: Double
    public let stratum: UInt8

    public func utc(atHostTime time: Double) -> Double {
        utcSeconds + time - hostSeconds
    }

    public func estimatedError(atHostTime time: Double) -> Double {
        // Holdover allowance, not a measured oscillator bound or accuracy guarantee.
        rootDistanceSeconds + abs(time - hostSeconds) * 0.0001
    }
}

public enum NTPError: LocalizedError {
    case invalidResponse(String)
    case unavailable(String)

    public var errorDescription: String? {
        switch self {
        case .invalidResponse(let detail): "Invalid NTP response: \(detail)"
        case .unavailable(let detail): "NTP synchronization failed: \(detail)"
        }
    }
}

enum NTPPacket {
    static let epochOffset = 2_208_988_800.0
    static let eraSeconds = 4_294_967_296.0

    static func timestamp(_ utc: Double) throws -> UInt64 {
        let ntp = utc + epochOffset
        guard ntp.isFinite, ntp >= 0, ntp < Double(UInt64.max) else {
            throw NTPError.invalidResponse("Timestamp is outside the supported range.")
        }
        let whole = floor(ntp)
        let seconds = UInt64(whole.truncatingRemainder(dividingBy: eraSeconds))
        let fraction = UInt64((ntp - whole) * eraSeconds)
        return seconds << 32 | fraction
    }

    static func utc(_ timestamp: UInt64, near reference: Double) -> Double {
        let seconds = Double(timestamp >> 32) + Double(timestamp & 0xffff_ffff) / eraSeconds
        let era = ((reference + epochOffset - seconds) / eraSeconds).rounded()
        return seconds + era * eraSeconds - epochOffset
    }

    static func read(_ data: Data, at offset: Int, bytes: Int) throws -> UInt64 {
        guard offset >= 0, bytes > 0, bytes <= 8, offset <= data.count - bytes else {
            throw NTPError.invalidResponse("Truncated binary field.")
        }
        return data[offset..<(offset + bytes)].reduce(UInt64(0)) { ($0 << 8) | UInt64($1) }
    }

    static func append(_ value: UInt64, bytes: Int, to data: inout Data) {
        for index in (0..<bytes).reversed() {
            data.append(UInt8(truncatingIfNeeded: value >> (index * 8)))
        }
    }

    static func response(
        _ data: Data, request: UInt64, sentUTC: Double,
        sentHost: Double, receivedHost: Double, server: String
    ) throws -> NTPClockSample {
        guard data.count >= 48 else { throw NTPError.invalidResponse("Packet is shorter than 48 bytes.") }
        let leap = data[0] >> 6
        let version = (data[0] >> 3) & 7
        guard leap != 3, [3, 4].contains(version), data[0] & 7 == 4,
              (1...15).contains(data[1]) else {
            throw NTPError.invalidResponse("Server is unsynchronized, refused service, or sent an invalid mode/version.")
        }
        guard try read(data, at: 24, bytes: 8) == request else {
            throw NTPError.invalidResponse("Response does not match the request.")
        }
        let receive = try read(data, at: 32, bytes: 8)
        let transmit = try read(data, at: 40, bytes: 8)
        guard receive != 0, transmit != 0 else {
            throw NTPError.invalidResponse("Server timestamps are missing.")
        }
        let t1 = utc(request, near: sentUTC)
        let t2 = utc(receive, near: t1)
        let t3 = utc(transmit, near: t1)
        let elapsed = receivedHost - sentHost
        let t4 = t1 + elapsed
        guard elapsed.isFinite, elapsed >= 0, t3 >= t2, t3 - t2 <= elapsed + 0.001 else {
            throw NTPError.invalidResponse("Inconsistent server or monotonic-clock timing.")
        }
        let delay = max(0, elapsed - (t3 - t2))
        let offset = ((t2 - t1) + (t3 - t4)) / 2
        let rootDelayBits = UInt32(try read(data, at: 4, bytes: 4))
        let rootDelay = Double(Int32(bitPattern: rootDelayBits)) / 65_536
        let dispersion = Double(try read(data, at: 8, bytes: 4)) / 65_536
        return NTPClockSample(
            server: server, hostSeconds: receivedHost, utcSeconds: t4 + offset,
            roundTripSeconds: delay,
            rootDistanceSeconds: delay / 2 + max(0, rootDelay) / 2 + dispersion,
            stratum: data[1]
        )
    }
}

public enum NTPClock {
    public static var hostSeconds: Double { CMClockGetTime(CMClockGetHostTimeClock()).seconds }

    public static func synchronize() async throws -> NTPClockSample {
        let servers = ["0.pool.ntp.org", "1.pool.ntp.org", "2.pool.ntp.org"]
        return try await withThrowingTaskGroup(of: Result<NTPClockSample, Error>.self) { group in
            for server in servers {
                group.addTask {
                    do { return .success(try await query(server: server)) }
                    catch { return .failure(error) }
                }
            }
            var best: NTPClockSample?
            var errors: [String] = []
            for try await result in group {
                switch result {
                case .success(let sample):
                    if best == nil || sample.roundTripSeconds < best!.roundTripSeconds { best = sample }
                case .failure(let error):
                    errors.append(error.localizedDescription)
                }
            }
            try Task.checkCancellation()
            guard let best else { throw NTPError.unavailable(errors.joined(separator: "; ")) }
            return best
        }
    }

    static func query(server: String, port: NWEndpoint.Port = 123) async throws -> NTPClockSample {
        let exchange = NTPExchange(server: server, port: port)
        return try await withTaskCancellationHandler {
            try await withCheckedThrowingContinuation { exchange.start($0) }
        } onCancel: { exchange.cancel() }
    }
}

private final class NTPExchange: @unchecked Sendable {
    private let queue = DispatchQueue(label: "camera.ntp")
    private let connection: NWConnection
    private let server: String
    private var continuation: CheckedContinuation<NTPClockSample, Error>?
    private var finished = false
    private var timeout: DispatchWorkItem?

    init(server: String, port: NWEndpoint.Port) {
        self.server = server
        connection = NWConnection(host: NWEndpoint.Host(server), port: port, using: .udp)
    }

    func start(_ continuation: CheckedContinuation<NTPClockSample, Error>) {
        queue.async { [self] in
            guard !self.finished else {
                continuation.resume(throwing: CancellationError())
                return
            }
            self.continuation = continuation
            let timeout = DispatchWorkItem { [weak self] in
                self?.complete(.failure(NTPError.unavailable("UDP query to \(self?.server ?? "") timed out.")))
            }
            self.timeout = timeout
            self.queue.asyncAfter(deadline: .now() + 4, execute: timeout)
            self.connection.stateUpdateHandler = { [weak self] state in
                guard let self, !self.finished else { return }
                switch state {
                case .ready: self.send()
                case .failed(let error): self.complete(.failure(error))
                default: break
                }
            }
            self.connection.start(queue: self.queue)
        }
    }

    func cancel() {
        queue.async { self.complete(.failure(CancellationError())) }
    }

    private func send() {
        let sentHost = NTPClock.hostSeconds
        let sentUTC = Date().timeIntervalSince1970
        do {
            let timestamp = try NTPPacket.timestamp(sentUTC)
            var packet = Data(repeating: 0, count: 40)
            packet[0] = 0x23
            NTPPacket.append(timestamp, bytes: 8, to: &packet)
            connection.send(content: packet, completion: .contentProcessed { [weak self] error in
                guard let self, !self.finished else { return }
                if let error { self.complete(.failure(error)); return }
                self.connection.receiveMessage { [weak self] data, _, _, error in
                    let receivedHost = NTPClock.hostSeconds
                    guard let self, !self.finished else { return }
                    do {
                        if let error { throw error }
                        guard let data else { throw NTPError.invalidResponse("Empty UDP response.") }
                        self.complete(.success(try NTPPacket.response(
                            data, request: timestamp, sentUTC: sentUTC,
                            sentHost: sentHost, receivedHost: receivedHost, server: self.server
                        )))
                    } catch { self.complete(.failure(error)) }
                }
            })
        } catch { complete(.failure(error)) }
    }

    private func complete(_ result: Result<NTPClockSample, Error>) {
        guard !finished else { return }
        finished = true
        timeout?.cancel()
        timeout = nil
        connection.stateUpdateHandler = nil
        connection.cancel()
        continuation?.resume(with: result)
        continuation = nil
    }
}
