// ECPS Console - recording self-test feed (2026-12-01): drives the app's Recorder (mac/Sources/Recorder.swift) with
// synthetic companion messages at their real rate, without the app, the links or a companion. Built and checked by
// tools/rec_selftest.py; recordings go to ECPS_REC_DIR.
//
//   rec_selftest run    100 ticks of 50 ms: CAM brain view 192 x 144 (ticks 0-59; frame numbers 30-34 never arrive,
//                       tick 40 is not a JPEG), CAM colour 480 x 360 (ticks 60-99), BRAIN every tick, TOF (two
//                       sensors, 8 x 8) every second tick, one MAP message (must not be recorded); stop; prints the
//                       recorder's state as JSON
//   rec_selftest kill   the same feed without an end (the test kills it: an unfinished recording must still read)
//   rec_selftest nostreams   10 ticks with the "streams" setting off: no ecl.bin, no cam.mp4
//   rec_selftest lowdisk     60 ticks with the free-space limit set above what the disk has, looked at every second:
//                            the streams stop (video finished), fc.tlog and the telemetry go on
//   rec_selftest manual      a recording started by hand, FC disarmed: it must go on; after the FC was armed once,
//                            disarming ends it (the 10 s are 1 s here)
//   rec_selftest probe <cam.mp4>   reads the video with AVFoundation (as QuickTime Player does): frame count, times

import AVFoundation
import CoreGraphics
import Foundation
import ImageIO

func jpeg(_ w: Int, _ h: Int, gray: Bool, _ k: Int) -> Data {
    let cs = gray ? CGColorSpaceCreateDeviceGray() : CGColorSpaceCreateDeviceRGB()
    let info = gray ? CGImageAlphaInfo.none.rawValue : CGImageAlphaInfo.noneSkipLast.rawValue
    let ctx = CGContext(data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: 0, space: cs, bitmapInfo: info)!
    ctx.setFillColor(gray ? CGColor(gray: 0.25, alpha: 1) : CGColor(red: 0.1, green: 0.3, blue: 0.5, alpha: 1))
    ctx.fill(CGRect(x: 0, y: 0, width: w, height: h))
    ctx.setFillColor(gray ? CGColor(gray: 0.9, alpha: 1) : CGColor(red: 1, green: 0.8, blue: 0.2, alpha: 1))
    ctx.fill(CGRect(x: (k * 4) % w, y: 0, width: max(4, w / 24), height: h))  // a bar that moves with the tick
    ctx.fill(CGRect(x: 0, y: (k * 2) % h, width: w, height: 2))
    let out = NSMutableData()
    let dst = CGImageDestinationCreateWithData(out, "public.jpeg" as CFString, 1, nil)!
    CGImageDestinationAddImage(dst, ctx.makeImage()!, [kCGImageDestinationLossyCompressionQuality: 0.6] as CFDictionary)
    CGImageDestinationFinalize(dst)
    return out as Data
}

func cam(kind: UInt8, _ w: Int, _ h: Int, frame: Int, _ data: Data) -> Data {
    var d = Data([kind])
    d.appendLE(UInt16(w)); d.appendLE(UInt16(h)); d.appendLE(UInt32(frame))
    d.append(data)
    return d
}

func brain(_ k: Int) -> Data {
    let n = 982, rows = 6, cols = 8, nfeat = 9
    var d = Data()
    d.appendLE(UInt32(k)); d.appendLE(UInt16(n)); d.append(contentsOf: [UInt8(rows), UInt8(cols), UInt8(nfeat)])
    d.append(contentsOf: (0..<n).map { UInt8(($0 + k) & 0xFF) })
    d.append(contentsOf: (0..<(2 * nfeat * rows * cols)).map { UInt8(($0 * 3 + k) & 0xFF) })
    return d
}

func tof(_ k: Int) -> Data {
    var d = Data([2])
    for (s, bearing) in [Int16(0), Int16(180)].enumerated() {
        d.appendLE(bearing); d.append(contentsOf: [8, UInt8(k % 20)])
        for i in 0..<64 {
            let v: Float16 = (s == 0 && i == 5) ? .nan : Float16(0.5 + 0.01 * Double(i) + 0.001 * Double(k) + Double(s))
            d.appendLE(v.bitPattern)
        }
    }
    return d
}

let mode = CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : "run"
if mode == "probe" {
    let asset = AVURLAsset(url: URL(fileURLWithPath: CommandLine.arguments[2]))
    guard let track = asset.tracks(withMediaType: .video).first, let reader = try? AVAssetReader(asset: asset) else {
        print("{\"error\": \"no video track\"}")
        exit(1)
    }
    let out = AVAssetReaderTrackOutput(track: track, outputSettings: nil)
    reader.add(out)
    reader.startReading()
    var pts: [Double] = []
    while let sb = out.copyNextSampleBuffer() {
        let t = CMSampleBufferGetPresentationTimeStamp(sb).seconds
        if CMSampleBufferGetNumSamples(sb) > 0, t.isFinite { pts.append(t) }  // the reader also hands out empty marker buffers
    }
    print(jsonString(["frames": pts.count, "pts": pts.map { ($0 * 1000).rounded() / 1000 }, "duration": jnum(asset.duration.seconds),
                      "width": Int(track.naturalSize.width), "height": Int(track.naturalSize.height),
                      "ok": reader.status == .completed]))
    exit(reader.status == .completed ? 0 : 1)
}
let rec = Recorder()
if mode == "manual" {
    Recorder.autoStopAfter = 1.0
    _ = rec.start(reason: "manual")
    func feed(_ armed: Bool, _ seconds: Double) {
        for _ in 0..<Int(seconds * 10) { rec.autoUpdate(armed: armed, fcFresh: true); Thread.sleep(forTimeInterval: 0.1) }
    }
    feed(false, 2.5)
    let kept = rec.active
    feed(true, 0.5)
    let armedOn = rec.active
    feed(false, 2.5)
    print(jsonString(["dir": rec.dir!.path, "kept_while_disarmed": kept, "on_while_armed": armedOn, "stopped_after_disarm": !rec.active]))
    exit(0)
}
rec.streams = mode != "nostreams"
let ticks = mode == "nostreams" ? 10 : mode == "lowdisk" ? 60 : 100
if mode == "lowdisk" {
    Recorder.streamMinFree = .max
    Recorder.spaceCheckFlushes = 2
}
let err = rec.start(reason: "selftest")
guard err.isEmpty else { print("{\"error\": \"\(err)\"}"); exit(1) }
print("{\"dir\": \"\(rec.dir!.path)\"}")
fflush(stdout)

// the pictures are made first, so that the feed keeps its 50 ms rhythm
let grays = (0..<100).map { jpeg(192, 144, gray: true, $0) }
let colours = (0..<100).map { jpeg(480, 360, gray: false, $0) }
var streamMax = 0.0  // the longest Recorder.stream call (it runs on the app's network queue)
func stream(_ typ: UInt8, _ body: Data) {
    let a = mono()
    rec.stream(typ, body)
    streamMax = max(streamMax, mono() - a)
}

var k = 0
let t0 = mono()
while mode == "kill" || k < ticks {
    if k < 60 || mode == "kill" {
        if mode == "kill" || !(30..<35).contains(k) {
            let body = k == 40 && mode != "kill" ? Data(repeating: 0x55, count: 200) : grays[k % 100]
            stream(3, cam(kind: 0, 192, 144, frame: k, body))
        }
    } else {
        stream(3, cam(kind: 1, 480, 360, frame: k, colours[k]))
    }
    stream(2, brain(k))
    if k % 2 == 0 { stream(5, tof(k)) }
    if k == 10 { stream(4, Data(repeating: 1, count: 64)) }  // MAP: not a recorded type
    rec.frame(Data(repeating: 0xFD, count: 20))  // the existing files keep working next to the streams
    if k % 5 == 0 { rec.ecpsMessage("tick", Data("{\"k\":\(k)}".utf8)) }
    k += 1
    let next = t0 + Double(k) * 0.05
    if next > mono() { Thread.sleep(forTimeInterval: next - mono()) }
}
rec.event("record", "selftest stop")
let snap = rec.snapshot()
rec.stop(wait: 5)
print(jsonString(["dir": rec.dir!.path, "cam": snap["cam"] ?? 0, "drops": snap["drops"] ?? 0, "MB": snap["MB"] ?? 0, "seconds": mono() - t0,
                  "stream_max_ms": streamMax * 1000]))
