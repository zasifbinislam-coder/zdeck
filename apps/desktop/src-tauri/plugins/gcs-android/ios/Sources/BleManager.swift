import CoreBluetooth
import Foundation
import GcsCore
import Tauri

/// One message to the Rust reader (same shape as the Android plugin's `PortEvent`).
struct PortEvent: Encodable {
  var d: String?
  var closed: Bool?
  var error: String?
}

struct ScanEntry: Encodable {
  var name: String
  var label: String
  var kind = "ble"
  var likely: Bool
  var rssi: Int
}

/// CoreBluetooth central for BLE UART modules. All state lives on `queue`.
final class BleManager: NSObject, CBCentralManagerDelegate, CBPeripheralDelegate {
  private let queue = DispatchQueue(label: "gcs.ble")
  private var central: CBCentralManager?
  private var stateWaiters: [() -> Void] = []
  private var found: [UUID: (p: CBPeripheral, entry: ScanEntry)] = [:]
  private var pending: [UUID: (profile: BleProfile?, channel: Channel, done: (Result<Int, Error>) -> Void)] = [:]
  private var ports: [Int: Port] = [:]
  private var nextId = 1

  final class Port {
    let peripheral: CBPeripheral
    let channel: Channel
    let profile: BleProfile
    var writeChar: CBCharacteristic?
    var notifyChar: CBCharacteristic?
    var backlog: [Data] = []
    var closed = false
    init(peripheral: CBPeripheral, channel: Channel, profile: BleProfile) {
      self.peripheral = peripheral
      self.channel = channel
      self.profile = profile
    }
  }

  struct BleError: LocalizedError {
    let message: String
    var errorDescription: String? { message }
  }

  // MARK: state

  var allowed: Bool { CBManager.authorization == .allowedAlways }
  var isOn: Bool { queue.sync { central?.state == .poweredOn } }

  /// Creates the central (this triggers the system permission prompt) and waits for a settled state.
  func requestAccess(_ done: @escaping (Bool) -> Void) {
    queue.async {
      if self.central == nil { self.central = CBCentralManager(delegate: self, queue: self.queue) }
      if self.central!.state == .unknown || CBManager.authorization == .notDetermined {
        self.stateWaiters.append { done(CBManager.authorization == .allowedAlways) }
      } else {
        done(CBManager.authorization == .allowedAlways)
      }
    }
  }

  func centralManagerDidUpdateState(_ c: CBCentralManager) {
    guard c.state != .unknown, CBManager.authorization != .notDetermined else { return }
    let w = stateWaiters
    stateWaiters = []
    w.forEach { $0() }
  }

  // MARK: scanning

  func scan(ms: Int, _ done: @escaping ([ScanEntry]) -> Void) {
    requestAccess { ok in
      self.queue.async {
        guard ok, let c = self.central, c.state == .poweredOn else { return done([]) }
        c.scanForPeripherals(withServices: nil, options: [CBCentralManagerScanOptionAllowDuplicatesKey: false])
        self.queue.asyncAfter(deadline: .now() + .milliseconds(ms)) {
          c.stopScan()
          done(self.cachedEntries())
        }
      }
    }
  }

  func cachedEntries() -> [ScanEntry] {
    found.values.map { $0.entry }.sorted { a, b in a.likely != b.likely ? a.likely : a.rssi > b.rssi }
  }

  func listCached() -> [ScanEntry] { queue.sync { cachedEntries() } }

  func centralManager(_ c: CBCentralManager, didDiscover p: CBPeripheral, advertisementData: [String: Any], rssi: NSNumber) {
    let name = (advertisementData[CBAdvertisementDataLocalNameKey] as? String) ?? p.name ?? ""
    let services = (advertisementData[CBAdvertisementDataServiceUUIDsKey] as? [CBUUID]) ?? []
    let label = name.isEmpty ? "BLE device" : name
    found[p.identifier] = (p, ScanEntry(name: portName(forPeripheral: p.identifier), label: label,
                                        likely: isTelemetryLike(name: name, services: services), rssi: rssi.intValue))
  }

  // MARK: ports

  func open(portName name: String, channel: Channel, _ done: @escaping (Result<Int, Error>) -> Void) {
    guard let id = peripheralId(fromPortName: name) else { return done(.failure(BleError(message: "unknown port \(name)"))) }
    requestAccess { ok in
      self.queue.async {
        guard ok, let c = self.central, c.state == .poweredOn else {
          return done(.failure(BleError(message: "Bluetooth is off or not allowed")))
        }
        let p = self.found[id]?.p ?? c.retrievePeripherals(withIdentifiers: [id]).first
        guard let p else { return done(.failure(BleError(message: "device not found; scan again"))) }
        p.delegate = self
        self.pending[id] = (nil, channel, done)
        c.connect(p)
        self.queue.asyncAfter(deadline: .now() + 15) {
          if let w = self.pending.removeValue(forKey: id) {
            c.cancelPeripheralConnection(p)
            w.done(.failure(BleError(message: "connection timed out")))
          }
        }
      }
    }
  }

  func centralManager(_ c: CBCentralManager, didConnect p: CBPeripheral) { p.discoverServices(nil) }

  func centralManager(_ c: CBCentralManager, didFailToConnect p: CBPeripheral, error: Error?) {
    pending.removeValue(forKey: p.identifier)?.done(.failure(error ?? BleError(message: "connect failed")))
  }

  func centralManager(_ c: CBCentralManager, didDisconnectPeripheral p: CBPeripheral, error: Error?) {
    if let w = pending.removeValue(forKey: p.identifier) { w.done(.failure(error ?? BleError(message: "disconnected"))) }
    for (id, port) in ports where port.peripheral.identifier == p.identifier && !port.closed {
      port.closed = true
      ports[id] = nil
      try? port.channel.send(PortEvent(closed: true, error: error?.localizedDescription))
    }
  }

  func peripheral(_ p: CBPeripheral, didDiscoverServices error: Error?) {
    guard let w = pending[p.identifier] else { return }
    let services = p.services ?? []
    guard let prof = matchProfile(serviceUUIDs: services.map { $0.uuid }), let svc = services.first(where: { $0.uuid == prof.service }) else {
      pending[p.identifier] = nil
      centralDisconnect(p)
      return w.done(.failure(BleError(message: "no BLE UART service found on this device")))
    }
    pending[p.identifier] = (prof, w.channel, w.done)
    p.discoverCharacteristics([prof.notify, prof.write], for: svc)
  }

  func peripheral(_ p: CBPeripheral, didDiscoverCharacteristicsFor s: CBService, error: Error?) {
    guard let w = pending[p.identifier], let prof = w.profile else { return }
    let chars = s.characteristics ?? []
    guard let rx = chars.first(where: { $0.uuid == prof.write }), let tx = chars.first(where: { $0.uuid == prof.notify }) else {
      pending[p.identifier] = nil
      centralDisconnect(p)
      return w.done(.failure(BleError(message: "UART characteristics missing")))
    }
    let port = Port(peripheral: p, channel: w.channel, profile: prof)
    port.writeChar = rx
    port.notifyChar = tx
    let id = nextId
    nextId += 1
    ports[id] = port
    pending[p.identifier] = nil
    p.setNotifyValue(true, for: tx)
    w.done(.success(id))
  }

  func peripheral(_ p: CBPeripheral, didUpdateValueFor ch: CBCharacteristic, error: Error?) {
    guard let data = ch.value, let port = ports.values.first(where: { $0.peripheral.identifier == p.identifier }) else { return }
    try? port.channel.send(PortEvent(d: data.base64EncodedString()))
  }

  func write(id: Int, data: Data) throws {
    try queue.sync {
      guard let port = ports[id], !port.closed else { throw BleError(message: "port closed") }
      port.backlog.append(data)
      flush(port)
    }
  }

  /// Sends queued bytes in MTU-sized chunks; resumes from `peripheralIsReady` when the radio is busy.
  private func flush(_ port: Port) {
    guard let ch = port.writeChar else { return }
    let p = port.peripheral
    let noResp = ch.properties.contains(.writeWithoutResponse)
    let type: CBCharacteristicWriteType = noResp ? .withoutResponse : .withResponse
    let mtu = max(20, p.maximumWriteValueLength(for: type))
    while !port.backlog.isEmpty {
      if noResp && !p.canSendWriteWithoutResponse { return }
      var head = port.backlog[0]
      let chunk = head.prefix(mtu)
      head.removeFirst(chunk.count)
      if head.isEmpty { port.backlog.removeFirst() } else { port.backlog[0] = head }
      p.writeValue(Data(chunk), for: ch, type: type)
    }
  }

  func peripheralIsReady(toSendWriteWithoutResponse p: CBPeripheral) {
    for port in ports.values where port.peripheral.identifier == p.identifier { flush(port) }
  }

  func close(id: Int) {
    queue.async {
      guard let port = self.ports.removeValue(forKey: id) else { return }
      port.closed = true
      self.centralDisconnect(port.peripheral)
    }
  }

  private func centralDisconnect(_ p: CBPeripheral) { central?.cancelPeripheralConnection(p) }
}
