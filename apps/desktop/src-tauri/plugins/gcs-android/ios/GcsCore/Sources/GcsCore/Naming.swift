import Foundation

/// BLE port names are `ble:<peripheral UUID>` (iOS hides MAC addresses).
public func portName(forPeripheral id: UUID) -> String { "ble:" + id.uuidString }

public func peripheralId(fromPortName name: String) -> UUID? {
  guard name.hasPrefix("ble:") else { return nil }
  return UUID(uuidString: String(name.dropFirst(4)))
}
