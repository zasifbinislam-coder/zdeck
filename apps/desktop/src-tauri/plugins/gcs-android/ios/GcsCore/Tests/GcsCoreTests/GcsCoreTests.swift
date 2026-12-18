import CoreBluetooth
import XCTest
@testable import GcsCore

final class PortNamingTests: XCTestCase {
  func testRoundTrip() {
    let u = UUID()
    XCTAssertEqual(peripheralId(fromPortName: portName(forPeripheral: u)), u)
  }
  func testRejectsUsbPrefix() { XCTAssertNil(peripheralId(fromPortName: "usb:1")) }
  func testRejectsBadUuid() { XCTAssertNil(peripheralId(fromPortName: "ble:zzz")) }
}

final class BleProfilesTests: XCTestCase {
  func testNordicRecognised() {
    let p = matchProfile(serviceUUIDs: [CBUUID(string: "180A"), CBUUID(string: "6E400001-B5A3-F393-E0A9-E50E24DCCA9E")])
    XCTAssertEqual(p?.notify, CBUUID(string: "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"))
    XCTAssertEqual(p?.write, CBUUID(string: "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"))
  }
  func testHm10Recognised() {
    let p = matchProfile(serviceUUIDs: [CBUUID(string: "FFE0")])
    XCTAssertEqual(p?.notify, CBUUID(string: "FFE1"))
    XCTAssertEqual(p?.write, CBUUID(string: "FFE1"))
  }
  func testUnknownServiceNil() { XCTAssertNil(matchProfile(serviceUUIDs: [CBUUID(string: "180F")])) }
  func testTelemetryNames() {
    for n in ["HC-08", "ELRS TX", "SkyDroid-H16", "ESP32-bridge"] { XCTAssertTrue(isTelemetryLike(name: n, services: []), n) }
    for n in ["AirPods Pro", "Zasif's Watch"] { XCTAssertFalse(isTelemetryLike(name: n, services: []), n) }
    XCTAssertTrue(isTelemetryLike(name: "x", services: [CBUUID(string: "FFE0")]))
  }
}
