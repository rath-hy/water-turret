"""See the camera from any browser. No ROS, no GUI: just OpenCV + the stdlib.

The Pi has no screen, so this serves a small web page instead:

    http://turret.local:8080/          live annotated video + target readout
    http://turret.local:8080/tag       a full-screen ArUco tag (open on a phone)
    http://turret.local:8080/frame.jpg the latest frame, to save

WebView knows nothing about ROS. web_view_node feeds it JPEG frames and
status fields (target position, patrol state, ...).
"""

import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

BOUNDARY = b'turretframe'


def marker_image(marker_id: int = 0, dictionary: str = 'DICT_5X5_50',
                 side_px: int = 600, border_frac: float = 0.25) -> np.ndarray:
    """Grayscale ArUco marker with a white margin (detectors need the margin)."""
    aruco = cv2.aruco
    d = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
    if hasattr(aruco, 'generateImageMarker'):
        marker = aruco.generateImageMarker(d, marker_id, side_px)
    else:
        marker = aruco.drawMarker(d, marker_id, side_px)
    pad = int(side_px * border_frac)
    return cv2.copyMakeBorder(marker, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)


INDEX_HTML = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Turret camera</title>
<style>
 body{margin:0;background:#111;color:#eee;font:16px/1.4 system-ui,sans-serif}
 main{display:flex;flex-wrap:wrap;gap:16px;padding:16px}
 img{max-width:100%;border:1px solid #333;background:#000;min-height:200px}
 .panel{min-width:260px;flex:1}
 .big{font:700 44px/1.1 ui-monospace,Menlo,monospace}
 .none{color:#f87171}.ok{color:#4ade80}
 table{border-collapse:collapse;font-family:ui-monospace,Menlo,monospace}
 td{padding:3px 12px 3px 0} a{color:#7dd3fc}
</style></head><body><main>
<img id="video" src="/stream" alt="camera stream">
<div class="panel">
 <div id="state" class="none">waiting for data...</div>
 <div class="big" id="dist">-</div>
 <div>straight-line distance to the target</div><br>
 <table>
  <tr><td>x (forward)</td><td id="x">-</td></tr>
  <tr><td>y (left)</td><td id="y">-</td></tr>
  <tr><td>z (up)</td><td id="z">-</td></tr>
  <tr><td>tag id</td><td id="id">-</td></tr>
  <tr><td>patrol</td><td id="patrol">-</td></tr>
  <tr><td>video</td><td id="fps">-</td></tr>
 </table>
 <p><a href="/tag" target="_blank">Show a tag on this device</a> &middot;
    <a href="/frame.jpg" download="turret.jpg">Save this frame</a></p>
</div></main>
<script>
const $ = id => document.getElementById(id);
const m = v => (v >= 0 ? ' ' : '') + v.toFixed(3) + ' m';
async function poll() {
  try {
    const s = await (await fetch('/status')).json();
    const t = s.target;
    if (t && t.age < 1.0) {
      const p = t.value;
      $('state').textContent = 'TARGET SEEN'; $('state').className = 'ok';
      $('dist').textContent = Math.hypot(p.x, p.y, p.z).toFixed(3) + ' m';
      $('x').textContent = m(p.x); $('y').textContent = m(p.y); $('z').textContent = m(p.z);
      $('id').textContent = p.marker_id >= 0 ? p.marker_id : 'color blob';
    } else {
      $('state').textContent = 'no target in view'; $('state').className = 'none';
      $('dist').textContent = '-';
    }
    $('patrol').textContent = s.patrol_state ? s.patrol_state.value : '(not running)';
    $('fps').textContent = s.fps ? s.fps.value.toFixed(1) + ' frames/s' : 'no frames yet';
  } catch (e) { $('state').textContent = 'lost connection to the Pi'; $('state').className = 'none'; }
  setTimeout(poll, 250);
}
poll();
</script></body></html>
"""

TAG_HTML = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tag {id}</title>
<style>
 html,body{{margin:0;height:100%;background:#fff;color:#333;font:15px system-ui,sans-serif}}
 body{{display:flex;flex-direction:column;align-items:center;justify-content:center;gap:12px}}
 img{{width:min(90vw,70vh);image-rendering:pixelated}}
</style></head><body>
<img src="/tag.png?id={id}" alt="ArUco tag {id}">
<div>DICT_5X5_50, id {id}. Turn screen brightness up.<br>
Measure the <b>black square</b> edge with a ruler and set <code>marker_size</code> to it (meters).</div>
</body></html>
"""


class _DualStackServer(ThreadingHTTPServer):
    """Listens on IPv6 and IPv4 at once. An iPhone hotspot can give the Mac only
    IPv6 (no 172.20.10.x address), so an IPv4-only server is unreachable from it."""

    address_family = socket.AF_INET6

    def server_bind(self):
        self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        super().server_bind()


def _make_server(host, port, handler):
    if host in ('', '::'):
        try:
            return _DualStackServer(('::', port), handler)
        except OSError:            # no IPv6 on this machine: fall back to IPv4 only
            host = '0.0.0.0'
    return ThreadingHTTPServer((host, port), handler)


class WebView:
    """Threaded HTTP server holding the latest frame and some status fields.

    host '::' (default) listens on every IPv4 and IPv6 address."""

    def __init__(self, port: int = 8080, host: str = '::'):
        self._cond = threading.Condition()
        self._jpeg = None
        self._seq = 0
        self._status = {}           # key -> (value, monotonic time it was set)
        self._frame_times = []
        self._running = False
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):  # keep the terminal quiet
                pass

            def do_GET(self):
                url = urlparse(self.path)
                query = parse_qs(url.query)
                try:
                    if url.path == '/':
                        self._send(200, 'text/html; charset=utf-8', INDEX_HTML.encode())
                    elif url.path == '/status':
                        self._send(200, 'application/json', json.dumps(view.status()).encode())
                    elif url.path == '/frame.jpg':
                        jpeg = view.latest_frame()
                        if jpeg is None:
                            self._send(503, 'text/plain', b'no frame yet')
                        else:
                            self._send(200, 'image/jpeg', jpeg)
                    elif url.path == '/stream':
                        self._stream()
                    elif url.path == '/tag':
                        tag_id = int(query.get('id', ['0'])[0])
                        self._send(200, 'text/html; charset=utf-8',
                                   TAG_HTML.format(id=tag_id).encode())
                    elif url.path == '/tag.png':
                        tag_id = int(query.get('id', ['0'])[0])
                        ok, png = cv2.imencode('.png', marker_image(tag_id))
                        self._send(200, 'image/png', png.tobytes())
                    else:
                        self._send(404, 'text/plain', b'not found')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except ValueError:
                    self._send(400, 'text/plain', b'bad request')

            def _send(self, code, content_type, body):
                self.send_response(code)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def _stream(self):
                self.send_response(200)
                self.send_header('Content-Type',
                                 'multipart/x-mixed-replace; boundary=' + BOUNDARY.decode())
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                seq = -1
                while view._running:
                    jpeg, seq = view.wait_frame(seq, timeout=1.0)
                    if jpeg is None:
                        continue
                    self.wfile.write(b'--' + BOUNDARY + b'\r\nContent-Type: image/jpeg\r\n'
                                     + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode()
                                     + jpeg + b'\r\n')

        self._server = _make_server(host, port, Handler)
        self._server.daemon_threads = True
        self.port = self._server.server_address[1]
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)

    def start(self):
        self._running = True
        self._thread.start()
        return self

    def stop(self):
        self._running = False
        with self._cond:
            self._cond.notify_all()
        self._server.shutdown()
        self._server.server_close()

    # -- data in -------------------------------------------------------------

    def set_frame(self, jpeg: bytes):
        now = time.monotonic()
        with self._cond:
            self._jpeg = jpeg
            self._seq += 1
            self._frame_times = [t for t in self._frame_times if now - t < 2.0] + [now]
            if len(self._frame_times) > 1:
                span = self._frame_times[-1] - self._frame_times[0]
                if span > 0:
                    self._status['fps'] = ((len(self._frame_times) - 1) / span, now)
            self._cond.notify_all()

    def set_status(self, key: str, value):
        with self._cond:
            self._status[key] = (value, time.monotonic())

    # -- data out ------------------------------------------------------------

    def latest_frame(self):
        with self._cond:
            return self._jpeg

    def wait_frame(self, last_seq: int, timeout: float):
        """Block until there's a frame newer than last_seq. Returns (jpeg, seq)."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq or not self._running, timeout)
            if self._seq == last_seq or self._jpeg is None:
                return None, last_seq
            return self._jpeg, self._seq

    def status(self) -> dict:
        now = time.monotonic()
        with self._cond:
            return {k: {'value': v, 'age': round(now - t, 3)}
                    for k, (v, t) in self._status.items()}


def encode_jpeg(image: np.ndarray, quality: int = 70) -> bytes:
    ok, buf = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError('JPEG encoding failed')
    return buf.tobytes()


def save_tag(path: str, marker_id: int = 0, dictionary: str = 'DICT_5X5_50'):
    """Write a printable PNG of a tag."""
    cv2.imwrite(path, marker_image(marker_id, dictionary))


def main(argv=None):
    """CLI: make_tag [--id 0] [--out tag0.png]  -> a PNG to print."""
    import argparse
    parser = argparse.ArgumentParser(description='Write a printable ArUco tag PNG.')
    parser.add_argument('--id', type=int, default=0)
    parser.add_argument('--dictionary', default='DICT_5X5_50')
    parser.add_argument('--out', default=None)
    args = parser.parse_args(argv)
    out = args.out or f'tag{args.id}.png'
    save_tag(out, args.id, args.dictionary)
    print(f'wrote {out}. Print it, then measure the black square edge and set '
          f'marker_size (meters) in turret.yaml.')
