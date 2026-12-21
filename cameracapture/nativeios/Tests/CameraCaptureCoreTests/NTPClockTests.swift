import Foundation
import Network
import Testing
@testable import CameraCaptureCore

private func ntpResponse(request: UInt64, received: Double, transmitted: Double) throws -> Data {
    var data = Data(repeating: 0, count: 48)
    data[0] = 0x24
    data[1] = 2
    for (offset, value) in [
        (24, request), (32, try NTPPacket.timestamp(received)), (40, try NTPPacket.timestamp(transmitted)),
    ] {
        var field = Data()
        NTPPacket.append(value, bytes: 8, to: &field)
        data.replaceSubrange(offset..<(offset + 8), with: field)
    }
    return data
}

@Test func ntpExchangeMapsMonotonicTimeToUTCWithDelayAndHoldover() throws {
    let t1 = 1_800_000_000.0
    let request = try NTPPacket.timestamp(t1)
    // Local clock is 0.1 seconds slow; symmetric transit takes 0.01 seconds each way.
    let response = try ntpResponse(request: request, received: t1 + 0.11, transmitted: t1 + 0.115)
    let sample = try NTPPacket.response(
        response, request: request, sentUTC: t1,
        sentHost: 100, receivedHost: 100.025, server: "test.invalid"
    )
    #expect(abs(sample.roundTripSeconds - 0.02) < 0.000002)
    #expect(abs(sample.utc(atHostTime: 101) - (t1 + 1.1)) < 0.000002)
    #expect(abs(sample.rootDistanceSeconds - 0.01) < 0.000002)
    #expect(sample.estimatedError(atHostTime: 200) > sample.rootDistanceSeconds)
}

@Test func ntpEraWrapAndInvalidPackets() throws {
    let utc = 2_208_988_900.125
    let request = try NTPPacket.timestamp(utc)
    #expect(abs(NTPPacket.utc(request, near: utc) - utc) < 0.000001)
    let valid = try ntpResponse(request: request, received: utc + 0.01, transmitted: utc + 0.015)
    for index in [0, 1, 24] {
        var invalid = valid
        invalid[index] = index == 0 ? 0xe4 : 0
        #expect(throws: NTPError.self) {
            try NTPPacket.response(
                invalid, request: request, sentUTC: utc,
                sentHost: 1, receivedHost: 1.025, server: "test.invalid"
            )
        }
    }
    #expect(throws: NTPError.self) {
        try NTPPacket.response(
            Data(valid.prefix(47)), request: request, sentUTC: utc,
            sentHost: 1, receivedHost: 1.025, server: "test.invalid"
        )
    }
}

@Test(.timeLimit(.minutes(1)))
func ntpClientReceivesUDPReplyAndCancelsPendingQuery() async throws {
    let listener = try NWListener(using: .udp, on: .any)
    let queue = DispatchQueue(label: "test.ntp.server")
    let (states, stateContinuation) = AsyncStream.makeStream(of: NWListener.State.self)
    listener.stateUpdateHandler = { stateContinuation.yield($0) }
    listener.newConnectionHandler = { connection in
        connection.start(queue: queue)
        connection.receiveMessage { data, _, _, _ in
            do {
                let request = try NTPPacket.read(try #require(data), at: 40, bytes: 8)
                let now = Date().timeIntervalSince1970
                let reply = try ntpResponse(request: request, received: now, transmitted: now)
                connection.send(content: reply, completion: .contentProcessed { _ in connection.cancel() })
            } catch {
                Issue.record("Loopback NTP server failed: \(error)")
                connection.cancel()
            }
        }
    }
    listener.start(queue: queue)
    defer {
        listener.cancel()
        stateContinuation.finish()
    }
    for await state in states {
        if case .ready = state { break }
        if case .failed(let error) = state { throw error }
    }
    let port = try #require(listener.port)
    let sample = try await NTPClock.query(server: "127.0.0.1", port: port)
    #expect(sample.server == "127.0.0.1")
    #expect(sample.stratum == 2)
    #expect(abs(sample.utc(atHostTime: NTPClock.hostSeconds) - Date().timeIntervalSince1970) < 0.1)
    let pending = Task { try await NTPClock.query(server: "127.0.0.1", port: port) }
    pending.cancel()
    do {
        _ = try await pending.value
        Issue.record("Cancelled NTP query unexpectedly succeeded.")
    } catch is CancellationError {
        // Cancellation must resume the continuation instead of hanging until timeout.
    } catch {
        Issue.record("Expected CancellationError, got \(error)")
    }
}
