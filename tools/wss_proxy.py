#!/usr/bin/env python3
"""TLS 终结代理：把 wss://<host>:8766 转发到内部明文 ws://127.0.0.1:8765。

用途：app.foxglove.dev 是 HTTPS 页面，浏览器禁止其连接 ws://（mixed content），
但允许 wss://。本机 foxglove_bridge 未编译 TLS 支持，故用本代理做 TLS 终结。

    Foxglove(HTTPS) --wss://192.168.100.140:8766--> [本代理] --ws://127.0.0.1:8765--> foxglove_bridge

纯 TCP 中继，不解析 WebSocket 帧；自签证书需在浏览器中手动信任一次。
"""
import argparse
import socket
import ssl
import sys
import threading

BUF = 65536


def pump(src: socket.socket, dst: socket.socket) -> None:
    """单方向转发，任一端关闭即结束。"""
    try:
        while True:
            data = src.recv(BUF)
            if not data:
                break
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def handle(client: ssl.SSLSocket, upstream_host: str, upstream_port: int) -> None:
    try:
        up = socket.create_connection((upstream_host, upstream_port), timeout=10)
    except OSError as exc:
        print(f"[proxy] 连接上游失败: {exc}", file=sys.stderr, flush=True)
        client.close()
        return
    up.settimeout(None)
    t1 = threading.Thread(target=pump, args=(client, up), daemon=True)
    t2 = threading.Thread(target=pump, args=(up, client), daemon=True)
    t1.start()
    t2.start()
    t1.join()
    t2.join()
    for s in (client, up):
        try:
            s.close()
        except OSError:
            pass


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--listen-port", type=int, default=8766)
    ap.add_argument("--upstream-host", default="127.0.0.1")
    ap.add_argument("--upstream-port", type=int, default=8765)
    ap.add_argument("--cert", default="/home/ouc/catkin_ws/certs/bridge.crt")
    ap.add_argument("--key", default="/home/ouc/catkin_ws/certs/bridge.key")
    args = ap.parse_args()

    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(args.cert, args.key)
    ctx.set_ciphers("ECDHE+AESGCM:ECDHE+CHACHA20:RSA+AESGCM:!aNULL:!MD5")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.listen_port))
    srv.listen(16)
    print(
        f"[proxy] wss://0.0.0.0:{args.listen_port} -> ws://{args.upstream_host}:{args.upstream_port}",
        flush=True,
    )

    while True:
        try:
            conn, addr = srv.accept()
        except OSError:
            break
        try:
            tls = ctx.wrap_socket(conn, server_side=True)
        except (ssl.SSLError, OSError) as exc:
            print(f"[proxy] TLS 握手失败 {addr}: {exc}", file=sys.stderr, flush=True)
            try:
                conn.close()
            except OSError:
                pass
            continue
        threading.Thread(
            target=handle, args=(tls, args.upstream_host, args.upstream_port), daemon=True
        ).start()
    return 0


if __name__ == "__main__":
    sys.exit(main())
