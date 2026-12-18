import CoreBluetooth
import Foundation

/// A BLE UART layout. `notify` is the characteristic the module sends on (its TX), `write` the one
/// we write to (its RX). Same table as the Android plugin and gcs-core `transport/ble.rs`.
public struct BleProfile: Equatable {
  public let service: CBUUID
  public let notify: CBUUID
  public let write: CBUUID
}

public let bleProfiles: [BleProfile] = [
  // Nordic UART
  BleProfile(service: CBUUID(string: "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"),
             notify: CBUUID(string: "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"),
             write: CBUUID(string: "6E400002-B5A3-F393-E0A9-E50E24DCCA9E")),
  // HM-10 / FFE0: one characteristic for both directions
  BleProfile(service: CBUUID(string: "FFE0"), notify: CBUUID(string: "FFE1"), write: CBUUID(string: "FFE1")),
  // Microchip transparent UART
  BleProfile(service: CBUUID(string: "49535343-FE7D-4AE5-8FA9-9FAFD205E455"),
             notify: CBUUID(string: "49535343-1E4D-4BD9-BA61-23C647249616"),
             write: CBUUID(string: "49535343-8841-43F4-A8D4-ECBE34729BB3")),
]

public func matchProfile(serviceUUIDs: [CBUUID]) -> BleProfile? {
  bleProfiles.first { p in serviceUUIDs.contains(p.service) }
}

private let telemetryNames = ["mlrs", "elrs", "expresslrs", "mavlink", "mav", "hm-10", "hm10", "hc-08", "jdy", "esp32", "drone", "telem", "uart", "ble-serial", "skydroid"]

/// A device that advertises a known UART service or has a telemetry-like name.
public func isTelemetryLike(name: String, services: [CBUUID]) -> Bool {
  if matchProfile(serviceUUIDs: services) != nil { return true }
  let n = name.lowercased()
  return telemetryNames.contains { n.contains($0) }
}
