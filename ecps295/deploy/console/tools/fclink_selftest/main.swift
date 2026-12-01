// ECPS Console - FC link self-test host (2026-12-01): the app's FCLink (mac/Sources/FCLink.swift) alone, without the
// app: it listens on <listen port> for a "router" on 127.0.0.1 that pushes FC frames from <router port>, and prints
// its state twice a second. Driven by tools/fclink_selftest.py.
//
//   fclink_selftest <router port> <listen port>

import Foundation

let router = UInt16(CommandLine.arguments[1])!, local = UInt16(CommandLine.arguments[2])!
let q = DispatchQueue(label: "ecps.net")
let fc = FCLink(queue: q)
q.async { fc.connect(host: "127.0.0.1", port: router, listenPort: local) }
let t0 = mono()
var n = 0
let timer = DispatchSource.makeTimerSource(queue: q)
timer.schedule(deadline: .now() + 0.1, repeating: 0.1)
timer.setEventHandler {
    fc.tick()
    n += 1
    if n % 5 == 0 {
        print(jsonString(["t": jnum(mono() - t0, 2), "hb_age": jnum(fc.hbAge, 2), "frames": fc.rxFrames, "armed": fc.armed]))
        fflush(stdout)
    }
}
timer.resume()
dispatchMain()
