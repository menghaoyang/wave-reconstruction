#!/usr/bin/env python3
"""带 CORS 头的静态文件服务，供 app.foxglove.dev 页面拉取布局 JSON 导入。

用法：python3 cors_file_server.py <port> <dir>
"""
import functools
import http.server
import socketserver
import sys


class Handler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Private-Network", "true")
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, *a):
        pass


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8091
    directory = sys.argv[2] if len(sys.argv) > 2 else "."
    socketserver.TCPServer.allow_reuse_address = True
    handler = functools.partial(Handler, directory=directory)
    with socketserver.TCPServer(("0.0.0.0", port), handler) as httpd:
        print("serving %s on :%d" % (directory, port), flush=True)
        httpd.serve_forever()


if __name__ == "__main__":
    main()
