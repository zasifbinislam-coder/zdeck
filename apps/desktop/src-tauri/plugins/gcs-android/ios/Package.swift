// swift-tools-version:5.9
import PackageDescription

let package = Package(
  name: "tauri-plugin-gcs-android",
  platforms: [.macOS(.v11), .iOS(.v15)],
  products: [
    .library(name: "tauri-plugin-gcs-android", type: .static, targets: ["tauri-plugin-gcs-android"])
  ],
  dependencies: [
    .package(name: "Tauri", path: "./.tauri/tauri-api"),
    .package(name: "GcsCore", path: "GcsCore")
  ],
  targets: [
    .target(
      name: "tauri-plugin-gcs-android",
      dependencies: [.byName(name: "Tauri"), .product(name: "GcsCore", package: "GcsCore")],
      path: "Sources"),
  ]
)
