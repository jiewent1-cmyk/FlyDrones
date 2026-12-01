// ECPS Console - session recording: every MAVLink frame as a .tlog (8-byte big-endian microseconds + the raw frame,
// readable by Mission Planner / pymavlink), the companion's TICK / STATUS messages and the console's own events as JSON
// lines, in ~/Library/Logs/ECPS Console/<start time>/ (not a synced folder). The map is not recorded.
//
// 2026-12-01: the companion's camera frames, brain view and ToF grids are recorded too (setting "streams", on by
// default; tools/rec_read.py reads and exports them):
//   ecl.bin   8 bytes "ECLREC1\n", then one record per message: <Q Unix microseconds (arrival at the Mac), <B ECL type
//             (2 BRAIN, 3 CAM, 5 TOF), <I body length, body. The body is what the web page receives:
//               CAM    <BHHI kind (0 brain view gray, 1 colour), w, h, frame no> + JPEG
//               BRAIN  <IHBBB tick, n, rows, cols, nfeat> + uint8 spike counts[n] + uint8 eye grids[2][nfeat][rows*cols]
//               TOF    <B count> + per sensor <hBB bearing, n, age (10 ms units)> + float16[n*n] slant ranges (NaN: none)
//   cam.mp4   the CAM frames as a video to look at (H.264; a frame is shown from its arrival time until the next one
//             arrives, so link stalls show as a frozen picture): see VideoTrack below
//   cam.json  the video's start time: Unix time of a moment in the video = t0_unix + its time in cam.mp4
// The companion sends one camera view at a time (the one the page shows: brain view or colour), so that is the one
// recorded. Frames the link lost are missing here as well (frame no has gaps).
//
// The network queue only appends to memory buffers; a separate queue writes them out every 0.5 s (2026-10-17: writing
// each of ~130 frames/s straight into a synced ~/Documents folder backed the network queue up by seconds).

import AVFoundation
import CoreVideo
import Foundation
import ImageIO

final class Recorder {
    private let io = DispatchQueue(label: "ecps.rec")
    private var timer: DispatchSourceTimer?
    private var files: [String: FileHandle] = [:]  // used on io only
    private var buf: [String: Data] = [:]  // filled on the caller's queue (net), swapped out under the lock
    private let lock = NSLock()
    private(set) var dir: URL?
    private(set) var bytes = 0
    private(set) var started = 0.0
    var auto = true  // start when the FC arms, stop 10 s after it disarms
    var streams = true  // also record the camera frames, brain view and ToF grids (read when a recording starts)
    private var disarmedSince = 0.0
    private var sawArmed = false  // the FC was armed during this recording: only then does disarming end it
    private(set) var active = false
    private var streamsOn = false  // this recording writes ecl.bin and cam.mp4
    private var video: VideoTrack?
    private var lowDisk = false  // set on io every spaceCheckFlushes flushes, read by stream(); under the lock
    private var flushes = 0  // io only
    private(set) var camFrames = 0  // CAM messages taken in this recording
    private(set) var streamDrops = 0  // stream messages left out because the disk did not keep up

    static let magic = Data("ECLREC1\n".utf8)
    static let streamTypes: Set<UInt8> = [2, 3, 5]  // ECLLink.T_BRAIN, T_CAM, T_TOF
    static let streamBacklogMax = 32 * 1024 * 1024  // bytes of ecl.bin waiting for the disk before messages are dropped
    static var streamMinFree: Int64 = 200 * 1024 * 1024  // below this the streams stop; tlog and telemetry carry on
    static var autoStopAfter = 10.0  // seconds disarmed before a recording of an armed FC stops
    static var spaceCheckFlushes = 20  // free space is looked at every 10 s, on the writing queue (the call can take long)

    /// ECPS_REC_DIR=<folder> puts the recordings there (tests: tools/rec_selftest.py).
    static var base: URL {
        if let d = ProcessInfo.processInfo.environment["ECPS_REC_DIR"], !d.isEmpty { return URL(fileURLWithPath: d) }
        return FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent("Library/Logs/ECPS Console")
    }

    static func freeBytes() -> Int64 {
        let v = try? FileManager.default.homeDirectoryForCurrentUser.resourceValues(forKeys: [.volumeAvailableCapacityForImportantUsageKey])
        return v?.volumeAvailableCapacityForImportantUsage ?? 0
    }

    @discardableResult
    func start(reason: String) -> String {
        if active { return L("已在记录", "already recording") }
        if Recorder.freeBytes() < 300 * 1024 * 1024 { return L("磁盘剩余空间不足 300 MB，未开始记录", "less than 300 MB of free disk space: not recording") }
        let f = DateFormatter()
        f.dateFormat = "yyyyMMdd_HHmmss"
        let d = Recorder.base.appendingPathComponent(f.string(from: Date()))
        do {
            try FileManager.default.createDirectory(at: d, withIntermediateDirectories: true)
            var hs: [String: FileHandle] = [:]
            for name in ["fc.tlog", "ecps.jsonl", "events.jsonl"] + (streams ? ["ecl.bin"] : []) {
                let p = d.appendingPathComponent(name)
                FileManager.default.createFile(atPath: p.path, contents: nil)
                hs[name] = try FileHandle(forWritingTo: p)
            }
            io.sync { files = hs }
        } catch {
            return L("无法创建记录目录：", "cannot create the recording folder: ") + error.localizedDescription
        }
        dir = d
        bytes = 0
        started = mono()
        active = true
        streamsOn = streams
        sawArmed = false
        camFrames = 0
        streamDrops = 0
        lock.lock()
        lowDisk = false
        lock.unlock()
        if streamsOn {
            append("ecl.bin", Recorder.magic)
            video = VideoTrack(dir: d)
        }
        let t = DispatchSource.makeTimerSource(queue: io)
        t.schedule(deadline: .now() + 0.5, repeating: 0.5)
        t.setEventHandler { [weak self] in self?.flush() }
        t.resume()
        timer = t
        event("record", L("开始记录（\(reason)）", "recording started (\(reason))"))
        Log.info("recording -> \(d.path)")
        return ""
    }

    /// wait > 0 (quitting): returns once the files are closed and the video is finished, or after that many seconds.
    func stop(wait: Double = 0) {
        guard active else { return }
        active = false
        timer?.cancel()
        timer = nil
        let v = video
        video = nil
        streamsOn = false
        let close = {
            self.flush()
            for h in self.files.values { try? h.close() }
            self.files = [:]
        }
        if wait > 0 { io.sync(execute: close) } else { io.async(execute: close) }
        v?.finish(wait: wait)
    }

    private func append(_ name: String, _ d: Data) {
        guard active else { return }
        lock.lock()
        buf[name, default: Data()].append(d)
        lock.unlock()
        bytes += d.count
    }

    private func flush() {
        flushes += 1
        let low = flushes % Recorder.spaceCheckFlushes == 0 ? Recorder.freeBytes() < Recorder.streamMinFree : nil
        lock.lock()
        let b = buf
        buf = [:]
        if let low = low { lowDisk = low }
        lock.unlock()
        // write(contentsOf:) throws; the older write(_:) raises an Objective-C exception on a full disk, which ends the app
        for (name, d) in b where !d.isEmpty { try? files[name]?.write(contentsOf: d) }
    }

    func frame(_ raw: Data) {
        guard active else { return }
        var d = Data()
        d.appendLE(UInt64(Date().timeIntervalSince1970 * 1e6).byteSwapped)  // big-endian microseconds
        d.append(raw)
        append("fc.tlog", d)
    }

    func ecpsMessage(_ kind: String, _ json: Data) {
        guard active else { return }
        var d = Data("{\"t\":\(String(format: "%.3f", Date().timeIntervalSince1970)),\"k\":\"\(kind)\",\"m\":".utf8)
        d.append(json)
        d.append(Data("}\n".utf8))
        append("ecps.jsonl", d)
    }

    /// A companion message for ecl.bin (BRAIN, CAM, TOF; anything else is ignored), CAM also for cam.mp4. Called on
    /// the network queue: it only appends to the memory buffer and hands the JPEG to the video queue.
    func stream(_ typ: UInt8, _ body: Data) {
        guard active, streamsOn, Recorder.streamTypes.contains(typ) else { return }
        lock.lock()
        let backlog = buf["ecl.bin"]?.count ?? 0
        let low = lowDisk
        lock.unlock()
        if low {
            streamsOn = false
            video?.finish()
            video = nil
            event("warning", L("磁盘剩余不足 200 MB：停止记录相机 / 大脑视图 / ToF（tlog 与遥测继续）",
                               "less than 200 MB of free disk space: camera / brain view / ToF recording stopped (tlog and telemetry go on)"))
            Log.info("recording: disk nearly full, streams stopped")
            return
        }
        if backlog > Recorder.streamBacklogMax {
            streamDrops += 1
            return
        }
        let now = Date().timeIntervalSince1970
        var d = Data(capacity: 13 + body.count)
        d.appendLE(UInt64(now * 1e6))
        d.append(typ)
        d.appendLE(UInt32(body.count))
        d.append(body)
        append("ecl.bin", d)
        if typ == 3, body.count > 9 {
            camFrames += 1
            video?.add(jpeg: body.subdata(in: (body.startIndex + 9)..<body.endIndex), t: now)
        }
    }

    func event(_ level: String, _ text: String) {
        guard active, let d = jsonData(["t": Date().timeIntervalSince1970, "level": level, "text": text]) else { return }
        append("events.jsonl", d + Data("\n".utf8))
    }

    /// Auto start / stop with the FC's arming state (10 Hz from AppCore). 2026-12-01: a recording started by hand
    /// with the FC disarmed (bench) was stopped after 10 s; now only a recording that saw the FC armed ends this way.
    func autoUpdate(armed: Bool, fcFresh: Bool) {
        guard auto else { return }
        if armed && fcFresh && !active { start(reason: L("飞控已解锁", "FC armed")) }
        if active {
            if armed { disarmedSince = 0; sawArmed = true } else if disarmedSince == 0 { disarmedSince = mono() }
            if sawArmed && disarmedSince > 0 && mono() - disarmedSince > Recorder.autoStopAfter && mono() - started > Recorder.autoStopAfter {
                event("record", L("停止记录（上锁 10 s）", "recording stopped (disarmed for 10 s)"))
                stop()
                disarmedSince = 0
            }
        }
    }

    func snapshot() -> [String: Any] {
        ["active": active, "auto": auto, "dir": dir?.path ?? "", "MB": jnum(Double(bytes) / 1048576, 2),
         "streams": active ? streamsOn : streams, "cam": camFrames, "drops": streamDrops]
    }
}

/// cam.mp4 of one recording: the camera frames as the console received them, H.264, each at its arrival time (so the
/// video runs in real time and a link stall is a frozen picture). For looking at a flight; the exact frames are in
/// ecl.bin. The picture size is set by the first frame (small frames, e.g. the 192 x 144 brain view, are enlarged by
/// a whole factor to at least 480 wide, pixels kept sharp); a later frame of another size (the operator switched
/// between brain view and colour) is fitted into it. Written in 2 s fragments, so a file the app did not finish
/// (crash, power) still plays up to the last fragment. Everything runs on its own queue: a slow encoder or disk only
/// costs video frames (counted in cam.json as skipped), never the network queue.
final class VideoTrack {
    private let q = DispatchQueue(label: "ecps.rec.video")
    private let dir: URL
    private let lock = NSLock()
    private var queued = 0  // frames handed over and not encoded yet (under the lock)
    private var overflow = 0  // frames refused because 40 were already waiting (under the lock)
    // used on q only
    private var writer: AVAssetWriter?
    private var input: AVAssetWriterInput?
    private var adaptor: AVAssetWriterInputPixelBufferAdaptor?
    private var width = 0, height = 0
    private var t0 = 0.0
    private var lastPts = CMTime.invalid
    private var frames = 0, skipped = 0
    private var failed = false, finished = false

    init(dir: URL) { self.dir = dir }

    /// Any queue.
    func add(jpeg: Data, t: Double) {
        lock.lock()
        if queued >= 40 {  // 2 s at 20 fps: opening the writer takes ~0.4 s, in which the first frames wait
            overflow += 1
            lock.unlock()
            return
        }
        queued += 1
        lock.unlock()
        q.async {
            self.encode(jpeg, t)
            self.lock.lock()
            self.queued -= 1
            self.lock.unlock()
        }
    }

    /// Any queue. wait > 0: returns when the file is complete, or after that many seconds.
    func finish(wait: Double = 0) {
        let sem = DispatchSemaphore(value: 0)
        q.async {
            self.finished = true
            guard let w = self.writer, w.status == .writing, !self.failed else {
                if self.writer != nil { self.writeInfo(complete: false) }
                sem.signal()
                return
            }
            self.input?.markAsFinished()
            if self.lastPts.isValid { w.endSession(atSourceTime: self.lastPts + CMTime(value: 50, timescale: 1000)) }
            w.finishWriting {
                self.q.async {
                    self.writeInfo(complete: w.status == .completed)
                    if w.status != .completed { Log.info("recording: cam.mp4 not finished: \(w.error?.localizedDescription ?? "?")") }
                    sem.signal()
                }
            }
        }
        if wait > 0 { _ = sem.wait(timeout: .now() + wait) }
    }

    private func open(_ img: CGImage, _ t: Double) -> Bool {
        var k = 1
        while img.width * k < 480 && k < 8 { k += 1 }
        width = (img.width * k + 1) & ~1  // H.264 wants even sizes
        height = (img.height * k + 1) & ~1
        let url = dir.appendingPathComponent("cam.mp4")
        do {
            let w = try AVAssetWriter(outputURL: url, fileType: .mp4)
            w.movieFragmentInterval = CMTime(value: 2, timescale: 1)
            let settings: [String: Any] = [
                AVVideoCodecKey: AVVideoCodecType.h264, AVVideoWidthKey: width, AVVideoHeightKey: height,
                AVVideoColorPropertiesKey: [AVVideoColorPrimariesKey: AVVideoColorPrimaries_ITU_R_709_2,
                                            AVVideoTransferFunctionKey: AVVideoTransferFunction_ITU_R_709_2,
                                            AVVideoYCbCrMatrixKey: AVVideoYCbCrMatrix_ITU_R_709_2],
                AVVideoCompressionPropertiesKey: [AVVideoAverageBitRateKey: max(300_000, width * height * 3),
                                                  AVVideoMaxKeyFrameIntervalDurationKey: 2,
                                                  AVVideoAllowFrameReorderingKey: false,
                                                  AVVideoExpectedSourceFrameRateKey: 20],
            ]
            let i = AVAssetWriterInput(mediaType: .video, outputSettings: settings)
            i.expectsMediaDataInRealTime = true
            let a = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: i, sourcePixelBufferAttributes: [
                kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA,
                kCVPixelBufferWidthKey as String: width, kCVPixelBufferHeightKey as String: height,
            ])
            guard w.canAdd(i) else { throw NSError(domain: "ecps.rec", code: 1, userInfo: [NSLocalizedDescriptionKey: "cannot add the video input"]) }
            w.add(i)
            guard w.startWriting() else { throw w.error ?? NSError(domain: "ecps.rec", code: 2) }
            w.startSession(atSourceTime: .zero)
            writer = w
            input = i
            adaptor = a
            t0 = t
            writeInfo(complete: false)
            Log.info("recording: cam.mp4 \(width) x \(height) (first frame \(img.width) x \(img.height))")
            return true
        } catch {
            Log.info("recording: cam.mp4 cannot be written (\(error.localizedDescription)); ecl.bin still has the frames")
            return false
        }
    }

    private func encode(_ jpeg: Data, _ t: Double) {
        guard !failed, !finished else { return }
        guard let src = CGImageSourceCreateWithData(jpeg as CFData, nil),
              let img = CGImageSourceCreateImageAtIndex(src, 0, nil), img.width > 0, img.height > 0 else {
            skipped += 1
            return
        }
        if writer == nil, !open(img, t) {
            failed = true
            return
        }
        guard let w = writer, let input = input, let adaptor = adaptor else { return }
        guard w.status == .writing else {
            failed = true
            Log.info("recording: cam.mp4 stopped (\(w.error?.localizedDescription ?? "writer status \(w.status.rawValue)")); ecl.bin still has the frames")
            writeInfo(complete: false)
            return
        }
        var waited = 0
        while !input.isReadyForMoreMediaData, waited < 40 {  // the encoder is briefly busy: up to 200 ms, on this queue only
            usleep(5000)
            waited += 1
        }
        var pb: CVPixelBuffer?
        guard input.isReadyForMoreMediaData, let pool = adaptor.pixelBufferPool,
              CVPixelBufferPoolCreatePixelBuffer(nil, pool, &pb) == kCVReturnSuccess, let buf = pb else {
            skipped += 1
            return
        }
        CVPixelBufferLockBaseAddress(buf, [])
        let drawn: Bool = {
            guard let ctx = CGContext(data: CVPixelBufferGetBaseAddress(buf), width: width, height: height, bitsPerComponent: 8,
                                      bytesPerRow: CVPixelBufferGetBytesPerRow(buf), space: CGColorSpaceCreateDeviceRGB(),
                                      bitmapInfo: CGImageAlphaInfo.noneSkipFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue) else { return false }
            ctx.setFillColor(CGColor(gray: 0, alpha: 1))
            ctx.fill(CGRect(x: 0, y: 0, width: width, height: height))
            let s = min(Double(width) / Double(img.width), Double(height) / Double(img.height))
            let dw = (Double(img.width) * s).rounded(), dh = (Double(img.height) * s).rounded()
            ctx.interpolationQuality = s == s.rounded() ? .none : .high  // whole factors keep the pixels sharp
            ctx.draw(img, in: CGRect(x: ((Double(width) - dw) / 2).rounded(), y: ((Double(height) - dh) / 2).rounded(), width: dw, height: dh))
            return true
        }()
        CVPixelBufferUnlockBaseAddress(buf, [])
        guard drawn else {
            skipped += 1
            return
        }
        var pts = CMTime(value: CMTimeValue(((t - t0) * 1000).rounded()), timescale: 1000)
        if lastPts.isValid, pts <= lastPts { pts = lastPts + CMTime(value: 1, timescale: 1000) }  // a burst, or the clock stepped back
        if adaptor.append(buf, withPresentationTime: pts) {
            frames += 1
            lastPts = pts
        } else {
            skipped += 1
        }
    }

    /// cam.json, written when the video starts (t0) and again when it ends (the counts).
    private func writeInfo(complete: Bool) {
        lock.lock()
        let over = overflow
        lock.unlock()
        let o: [String: Any] = ["file": "cam.mp4", "t0_unix": jnum(t0, 3), "width": width, "height": height,
                                "frames": frames, "skipped": skipped + over, "complete": complete]
        try? jsonData(o)?.write(to: dir.appendingPathComponent("cam.json"))
    }
}
