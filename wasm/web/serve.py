#!/usr/bin/env python3
# Static server with the cross-origin isolation headers that threads need.
import http.server, sys, functools
class H(http.server.SimpleHTTPRequestHandler):
    def guess_type(self, path):
        # The emulator's loader script has no extension.
        if '.' not in path.rsplit('/', 1)[-1]:
            return 'text/javascript'
        return super().guess_type(path)
    def end_headers(self):
        self.send_header("Cross-Origin-Opener-Policy", "same-origin")
        self.send_header("Cross-Origin-Embedder-Policy", "require-corp")
        self.send_header("Cache-Control", "no-store")
        super().end_headers()
    def log_message(self, *a): pass
port = int(sys.argv[1]) if len(sys.argv) > 1 else 8000
http.server.ThreadingHTTPServer(("127.0.0.1", port), H).serve_forever()
