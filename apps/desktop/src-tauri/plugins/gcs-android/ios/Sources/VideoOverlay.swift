import AVFoundation
import UIKit
import WebKit

struct VideoStatus: Encodable {
  var state: String
  var error: String?
  var width: Int
  var height: Int
}

private final class PlayerView: UIView {
  override class var layerClass: AnyClass { AVPlayerLayer.self }
  var playerLayer: AVPlayerLayer { layer as! AVPlayerLayer }
}

/// Native HLS / MP4 / progressive player placed over (or, with `behind`, under a transparent)
/// WKWebView. RTSP is not supported by AVFoundation. Use from the main thread only.
final class VideoOverlay {
  private var view: PlayerView?
  private var player: AVPlayer?
  private var observers: [NSKeyValueObservation] = []
  private var endObserver: NSObjectProtocol?
  private(set) var status = VideoStatus(state: "idle", error: nil, width: 0, height: 0)

  /// `rect` is in device pixels like on Android (CSS px x devicePixelRatio); UIKit wants points.
  func show(url: String, rect: CGRect, behind: Bool, in webView: WKWebView) throws {
    let lower = url.lowercased()
    if lower.hasPrefix("rtsp://") || lower.hasPrefix("rtsps://") {
      status = VideoStatus(state: "error", error: "RTSP video is not supported on iPhone yet. Use an HLS (.m3u8), MP4 or MJPEG address.", width: 0, height: 0)
      throw NSError(domain: "gcs", code: 1, userInfo: [NSLocalizedDescriptionKey: status.error!])
    }
    guard let u = URL(string: url) else { throw NSError(domain: "gcs", code: 2, userInfo: [NSLocalizedDescriptionKey: "bad video address"]) }
    let scale = max(1, UIScreen.main.scale)
    let frame = CGRect(x: rect.minX / scale, y: rect.minY / scale, width: rect.width / scale, height: rect.height / scale)

    if player != nil, view != nil, currentURL == u {
      place(frame: frame, behind: behind, in: webView)
      return
    }
    hide()
    let v = PlayerView(frame: frame)
    v.backgroundColor = .black
    v.isUserInteractionEnabled = false
    v.playerLayer.videoGravity = .resizeAspect
    let item = AVPlayerItem(url: u)
    let p = AVPlayer(playerItem: item)
    v.playerLayer.player = p
    view = v
    player = p
    currentURL = u
    place(frame: frame, behind: behind, in: webView)
    status = VideoStatus(state: "connecting", error: nil, width: 0, height: 0)

    observers.append(item.observe(\.status, options: [.new]) { [weak self] it, _ in
      if it.status == .failed { self?.status = VideoStatus(state: "error", error: it.error?.localizedDescription ?? "video failed", width: 0, height: 0) }
    })
    observers.append(item.observe(\.presentationSize, options: [.new]) { [weak self] it, _ in
      guard let self, self.status.state == "playing" else { return }
      self.status.width = Int(it.presentationSize.width)
      self.status.height = Int(it.presentationSize.height)
    })
    observers.append(p.observe(\.timeControlStatus, options: [.new]) { [weak self] pl, _ in
      guard let self, self.status.state != "error" else { return }
      switch pl.timeControlStatus {
      case .playing:
        let s = pl.currentItem?.presentationSize ?? .zero
        self.status = VideoStatus(state: "playing", error: nil, width: Int(s.width), height: Int(s.height))
      case .waitingToPlayAtSpecifiedRate: self.status = VideoStatus(state: "connecting", error: nil, width: 0, height: 0)
      default: break
      }
    })
    endObserver = NotificationCenter.default.addObserver(forName: .AVPlayerItemDidPlayToEndTime, object: item, queue: .main) { [weak self] _ in
      self?.status = VideoStatus(state: "ended", error: nil, width: 0, height: 0)
    }
    p.play()
  }

  private var currentURL: URL?

  private func place(frame: CGRect, behind: Bool, in webView: WKWebView) {
    guard let v = view, let parent = webView.superview else { return }
    v.frame = frame
    if v.superview !== parent {
      if behind { parent.insertSubview(v, belowSubview: webView) } else { parent.addSubview(v) }
    }
    if behind {
      // A transparent web view lets the video show through while the glass overlays stay on top.
      webView.isOpaque = false
      webView.backgroundColor = .clear
      webView.scrollView.backgroundColor = .clear
      parent.insertSubview(v, belowSubview: webView)
    } else {
      parent.bringSubviewToFront(v)
    }
  }

  func hide() {
    observers.removeAll()
    if let e = endObserver { NotificationCenter.default.removeObserver(e) }
    endObserver = nil
    player?.pause()
    view?.playerLayer.player = nil
    view?.removeFromSuperview()
    view = nil
    player = nil
    currentURL = nil
    status = VideoStatus(state: "idle", error: nil, width: 0, height: 0)
  }
}
