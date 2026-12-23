# Copyright 2026 Open Source Robotics Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""HTTP static asset and /site_file server for the rmf_site_viz web UI."""

import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import mimetypes
import os
import shutil
import subprocess
import sys
import threading
from urllib.parse import urlparse
import webbrowser


def _read_site_file(site_file: str) -> bytes | None:
    if not site_file or not os.path.isfile(site_file):
        return None
    with open(site_file, 'rb') as f:
        return f.read()


class VizRequestHandler(SimpleHTTPRequestHandler):
    """Serve rmf_site_viz static WASM assets and the /site_file endpoint."""

    extensions_map = {
        **SimpleHTTPRequestHandler.extensions_map,
        '.wasm': 'application/wasm',
        '.js': 'application/javascript',
        '.mjs': 'application/javascript',
    }

    def __init__(self, *args, site_file: str = '', **kwargs):
        self._site_file = site_file
        super().__init__(*args, **kwargs)

    def end_headers(self):
        self.send_header('Access-Control-Allow-Origin', '*')
        super().end_headers()

    def _send_bytes(self, status: int, content_type: str, payload: bytes, *, send_body: bool):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        if send_body:
            self.wfile.write(payload)

    def _handle_custom_route(self, *, send_body: bool) -> bool:
        route = urlparse(self.path).path
        if route == '/site_file':
            data = _read_site_file(self._site_file)
            if data is not None:
                self._send_bytes(200, 'application/json', data, send_body=send_body)
            else:
                msg = f'Site file not found: {self._site_file}'.encode('utf-8')
                self._send_bytes(404, 'text/plain', msg, send_body=send_body)
            return True

        if route in ('/', ''):
            self.send_response(302)
            self.send_header('Location', '/viz.html')
            self.end_headers()
            return True

        return False

    def do_HEAD(self):
        if not self._handle_custom_route(send_body=False):
            super().do_HEAD()

    def do_GET(self):
        if not self._handle_custom_route(send_body=True):
            super().do_GET()


def _open_browser(url: str) -> None:
    if shutil.which('xdg-open'):
        try:
            subprocess.Popen(
                ['xdg-open', url],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            return
        except OSError:
            pass
    webbrowser.open(url)


def main(argv=None) -> int:
    mimetypes.add_type('application/wasm', '.wasm')
    parser = argparse.ArgumentParser(
        description='Serve rmf_site_viz WASM assets and /site_file over HTTP.'
    )
    parser.add_argument(
        '--web-dir',
        required=True,
        help='Directory containing viz.html and compiled rmf_site_viz_web assets.',
    )
    parser.add_argument(
        '--site-file',
        default='',
        help='Path to the .site.json file served at /site_file.',
    )
    parser.add_argument(
        '--host',
        default='127.0.0.1',
        help='Bind host (default: 127.0.0.1).',
    )
    parser.add_argument(
        '--port',
        type=int,
        default=8080,
        help='HTTP listen port (default: 8080).',
    )
    parser.add_argument(
        '--open-browser',
        action='store_true',
        help='Automatically open the visualizer URL in the default browser.',
    )
    args, _ = parser.parse_known_args(argv)

    web_dir = os.path.abspath(args.web_dir)
    if not os.path.isdir(web_dir):
        print(f'[viz_web_server] web_dir does not exist: {web_dir}', file=sys.stderr)
        return 1

    wasm_bundle = os.path.join(web_dir, 'rmf_site_viz_web_bg_optimized.wasm')
    if not os.path.isfile(wasm_bundle):
        print(
            '[viz_web_server] Warning: WASM bundle not found at '
            f'{wasm_bundle}. Run rmf_site_viz/scripts/build-web.sh first.',
            file=sys.stderr,
        )

    handler = partial(VizRequestHandler, directory=web_dir, site_file=args.site_file)
    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer((args.host, args.port), handler)

    url = f'http://{args.host}:{args.port}/viz.html'
    print(
        f'[viz_web_server] Serving {web_dir} at {url} '
        f'(site_file={args.site_file or "<none>"})',
        flush=True,
    )

    if args.open_browser:
        threading.Timer(0.5, _open_browser, args=(url,)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
