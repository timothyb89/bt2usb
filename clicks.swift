
import Foundation
import CoreGraphics

let mask: CGEventMask =
    (1 << CGEventType.leftMouseDown.rawValue) |
    (1 << CGEventType.leftMouseUp.rawValue)

let callback: CGEventTapCallBack = { _, type, event, _ in
    let kind = type == .leftMouseDown ? "DOWN" : "UP"
    let count = event.getIntegerValueField(.mouseEventClickState)
    let timestampMillis = Int64(Date().timeIntervalSince1970 * 1000)
    let timestamp = String(
        format: "%lld.%03lld",
        timestampMillis / 1000,
        timestampMillis % 1000
    )
    print("[\(timestamp)] \(kind) clickCount=\(count)")
    fflush(stdout)
    return Unmanaged.passUnretained(event)
}

guard let tap = CGEvent.tapCreate(
    tap: .cgSessionEventTap,
    place: .headInsertEventTap,
    options: .listenOnly,
    eventsOfInterest: mask,
    callback: callback,
    userInfo: nil
) else {
    fatalError("Check Input Monitoring permissions")
}

let source = CFMachPortCreateRunLoopSource(
    kCFAllocatorDefault, tap, 0
)
CFRunLoopAddSource(CFRunLoopGetCurrent(), source, .commonModes)
CGEvent.tapEnable(tap: tap, enable: true)
CFRunLoopRun()
