"""Web view: the HTTP server works, and the tag it serves is detectable."""

import json
import urllib.request

import cv2
import numpy as np
import pytest

from turret_perception.detectors import ArucoDetector
from turret_perception.web_view import WebView, encode_jpeg, marker_image


@pytest.fixture
def view():
    v = WebView(port=0, host='127.0.0.1').start()   # port 0 = any free port
    yield v
    v.stop()


def get(view, path):
    with urllib.request.urlopen(f'http://127.0.0.1:{view.port}{path}', timeout=2) as r:
        return r.status, r.headers.get('Content-Type'), r.read()


def test_index_page(view):
    status, ctype, body = get(view, '/')
    assert status == 200 and 'text/html' in ctype
    assert b'/stream' in body


def test_frame_and_status(view):
    with pytest.raises(urllib.error.HTTPError):
        get(view, '/frame.jpg')          # 503 before any frame
    jpeg = encode_jpeg(np.zeros((48, 64, 3), np.uint8))
    view.set_frame(jpeg)
    view.set_frame(jpeg)
    view.set_status('target', {'x': 1.0, 'y': 0.0, 'z': 0.0, 'marker_id': 0})
    status, ctype, body = get(view, '/frame.jpg')
    assert ctype == 'image/jpeg' and body == jpeg
    s = json.loads(get(view, '/status')[2])
    assert s['target']['value']['x'] == 1.0
    assert s['target']['age'] >= 0.0
    assert 'fps' in s


def test_stream_sends_frames(view):
    jpeg = encode_jpeg(np.full((48, 64, 3), 128, np.uint8))
    view.set_frame(jpeg)
    with urllib.request.urlopen(f'http://127.0.0.1:{view.port}/stream', timeout=2) as r:
        assert 'multipart/x-mixed-replace' in r.headers.get('Content-Type')
        chunk = r.read(len(jpeg))     # boundary + headers + most of the frame; never blocks
    assert jpeg[:100] in chunk


def test_tag_pages(view):
    assert get(view, '/tag?id=3')[1].startswith('text/html')
    status, ctype, png = get(view, '/tag.png?id=3')
    assert ctype == 'image/png'
    image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
    K = np.array([[600.0, 0, image.shape[1] / 2], [0, 600.0, image.shape[0] / 2], [0, 0, 1]])
    dets = ArucoDetector('DICT_5X5_50', 0.10).detect(image, K)
    assert [d.marker_id for d in dets] == [3]


def test_marker_image_has_white_margin():
    img = marker_image(0, side_px=100, border_frac=0.25)
    assert img.shape == (150, 150)
    assert img[0, :].min() == 255 and img[:, 0].min() == 255
