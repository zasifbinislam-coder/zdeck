// swift-tools-version:5.9
import PackageDescription

// Pure logic with no Tauri/UIKit dependency, so `swift test` runs on the Mac.
let package = Package(
  name: "GcsCore",
  platforms: [.macOS(.v11), .iOS(.v15)],
  products: [.library(name: "GcsCore", targets: ["GcsCore"])],
  targets: [
    .target(name: "GcsCore"),
    .testTarget(name: "GcsCoreTests", dependencies: ["GcsCore"]),
  ]
)
