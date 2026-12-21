import CoreMedia
import Foundation

public struct CaptureClockAnchor: Codable, Sendable {
    public let sourceTimeValue: Int64
    public let sourceTimeScale: Int32
    public let hostSeconds: Double
    public let utcSeconds: Double
    public let estimatedErrorSeconds: Double
    public let synchronization: NTPClockSample
}

public struct RecordingClockMetadata: Codable, Sendable {
    public let schemaVersion: Int
    public let recordingID: String
    public let experimentID: UUID
    public var videoTrackID: UInt32?
    public var mediaTimeScale: UInt32?
    public var firstMediaTime: UInt64?
    public var anchors: [CaptureClockAnchor]

    public func mediaTime(for anchor: CaptureClockAnchor) throws -> UInt64 {
        guard let first = anchors.first, let firstMediaTime, let mediaTimeScale else {
            throw CameraError.invalidRecording("MP4 capture clock has no media-time mapping.")
        }
        let delta = CMTimeSubtract(
            CMTime(value: anchor.sourceTimeValue, timescale: anchor.sourceTimeScale),
            CMTime(value: first.sourceTimeValue, timescale: first.sourceTimeScale)
        )
        let ticks = CMTimeConvertScale(delta, timescale: Int32(mediaTimeScale), method: .roundHalfAwayFromZero).value
        guard ticks >= 0, UInt64(ticks) <= UInt64.max - firstMediaTime else {
            throw CameraError.invalidRecording("MP4 capture clock moved backwards or overflowed.")
        }
        return firstMediaTime + UInt64(ticks)
    }

    public func trailer() throws -> Data {
        guard let track = videoTrackID, !anchors.isEmpty else {
            throw CameraError.invalidRecording("MP4 capture clock is incomplete.")
        }
        var result = Data()
        for anchor in anchors {
            // Version 1 uses a 64-bit media_time; all fields are network byte order.
            NTPPacket.append(32, bytes: 4, to: &result)
            result.append(contentsOf: "prft".utf8)
            NTPPacket.append(0x01000000, bytes: 4, to: &result)
            NTPPacket.append(UInt64(track), bytes: 4, to: &result)
            NTPPacket.append(try NTPPacket.timestamp(anchor.utcSeconds), bytes: 8, to: &result)
            NTPPacket.append(try mediaTime(for: anchor), bytes: 8, to: &result)
        }
        let json = try JSONEncoder().encode(self)
        NTPPacket.append(UInt64(24 + json.count), bytes: 4, to: &result)
        result.append(contentsOf: "uuid".utf8)
        result.append(contentsOf: Self.uuid)
        result.append(json)
        return result
    }

    // Application-specific companion to standard prft, carrying quality/provenance.
    public static let uuid: [UInt8] = [
        0xe6, 0x4b, 0x87, 0x01, 0x23, 0xa9, 0x4b, 0x6a,
        0x9b, 0x82, 0x9a, 0x4f, 0x18, 0xce, 0x4d, 0x31,
    ]
}

struct MP4Box {
    let type: String
    let payload: Data

    static func parse(_ data: Data) throws -> [MP4Box] {
        var result: [MP4Box] = []
        var offset = 0
        while offset < data.count {
            guard data.count - offset >= 8 else {
                throw CameraError.invalidRecording("Truncated MP4 box header.")
            }
            let size32 = try NTPPacket.read(data, at: offset, bytes: 4)
            let type = String(decoding: data[(offset + 4)..<(offset + 8)], as: UTF8.self)
            let headerSize = size32 == 1 ? 16 : 8
            let size = size32 == 1 ? try NTPPacket.read(data, at: offset + 8, bytes: 8)
                : size32 == 0 ? UInt64(data.count - offset) : size32
            guard size >= headerSize, size <= data.count - offset else {
                throw CameraError.invalidRecording("Invalid MP4 box size.")
            }
            let end = offset + Int(size)
            // Media payloads are not needed to identify track IDs and decode times.
            let payload = type == "mdat" ? Data() : data.subdata(in: (offset + headerSize)..<end)
            result.append(MP4Box(type: type, payload: payload))
            offset = end
        }
        return result
    }

    static func videoTrack(in initialization: Data) throws -> (id: UInt32, scale: UInt32) {
        guard let moov = try parse(initialization).first(where: { $0.type == "moov" }) else {
            throw CameraError.invalidRecording("MP4 initialization has no movie box.")
        }
        for trak in try parse(moov.payload) where trak.type == "trak" {
            let children = try parse(trak.payload)
            guard let tkhd = children.first(where: { $0.type == "tkhd" }),
                  let mdia = children.first(where: { $0.type == "mdia" }) else { continue }
            let media = try parse(mdia.payload)
            guard let hdlr = media.first(where: { $0.type == "hdlr" }),
                  hdlr.payload.count >= 12,
                  String(decoding: hdlr.payload[8..<12], as: UTF8.self) == "vide",
                  let mdhd = media.first(where: { $0.type == "mdhd" }),
                  !tkhd.payload.isEmpty, !mdhd.payload.isEmpty else { continue }
            guard tkhd.payload[0] <= 1, mdhd.payload[0] <= 1 else {
                throw CameraError.invalidRecording("Unsupported MP4 track-header version.")
            }
            let id = UInt32(try NTPPacket.read(tkhd.payload, at: tkhd.payload[0] == 1 ? 20 : 12, bytes: 4))
            let scale = UInt32(try NTPPacket.read(mdhd.payload, at: mdhd.payload[0] == 1 ? 20 : 12, bytes: 4))
            guard id > 0, scale > 0, scale <= Int32.max else {
                throw CameraError.invalidRecording("Invalid MP4 video track identity/timescale.")
            }
            return (id, scale)
        }
        throw CameraError.invalidRecording("MP4 initialization has no video track.")
    }

    static func firstDecodeTime(in fragment: Data, trackID: UInt32) throws -> UInt64 {
        for moof in try parse(fragment) where moof.type == "moof" {
            for traf in try parse(moof.payload) where traf.type == "traf" {
                let boxes = try parse(traf.payload)
                guard let tfhd = boxes.first(where: { $0.type == "tfhd" }),
                      try NTPPacket.read(tfhd.payload, at: 4, bytes: 4) == trackID,
                      let tfdt = boxes.first(where: { $0.type == "tfdt" }), !tfdt.payload.isEmpty else { continue }
                guard tfdt.payload[0] <= 1 else {
                    throw CameraError.invalidRecording("Unsupported MP4 fragment-time version.")
                }
                return try NTPPacket.read(tfdt.payload, at: 4, bytes: tfdt.payload[0] == 1 ? 8 : 4)
            }
        }
        throw CameraError.invalidRecording("MP4 fragment has no video decode timestamp.")
    }
}
