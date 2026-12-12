#!/usr/bin/env python3
"""map_transfer_server - serves saved map files to the laptop (Jetson).

The laptop pulls: it lists the files of a map (with SHA-256), downloads them, verifies the
checksums and then confirms.  Nothing on the Jetson is ever modified.

File bytes travel over a small read-only HTTP server (TCP: real flow control, a 30 MB pose graph
takes seconds).  Bulk data over DDS/UDP stalls badly when the kernel socket buffers are small
(Ubuntu default 212 KB); the ROS chunk service remains as a fallback when HTTP is unreachable.
The HTTP server only answers GET /maps/<map name>/<file name> for files directly inside a saved
map directory; names are validated, there is no listing and no write access.
"""
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
import re
import socket
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from autonomous_mapper_interfaces.srv import ConfirmTransfer, GetMapChunk, ListMapFiles

SAFE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$')


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


class MapTransferServer(Node):

    def __init__(self):
        super().__init__('map_transfer_server', namespace='autonomous_mapper')
        self.root = self.declare_parameter('maps_root', '/root/rocky_final/maps').value
        self.pub = self.create_publisher(String, 'transfer_confirmed', 10)
        self.create_service(ListMapFiles, 'list_map_files', self.on_list)
        self.create_service(GetMapChunk, 'get_map_chunk', self.on_chunk)
        self.create_service(ConfirmTransfer, 'confirm_transfer', self.on_confirm)
        self.http_port = int(self.declare_parameter('http_port', 8765).value)   # 0 disables HTTP
        # address to listen on: '0.0.0.0' = all interfaces, or e.g. the wired address only
        self.http_bind = self.declare_parameter('http_bind', '0.0.0.0').value
        self.urls_hosts = []
        if self.http_port:
            self._start_http()
        self.get_logger().info('serving maps from %s%s' % (
            self.root, (' (HTTP port %d)' % self.http_port) if self.http_port else ''))

    def _start_http(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                parts = self.path.split('?')[0].strip('/').split('/')
                if len(parts) != 3 or parts[0] != 'maps' or not SAFE.match(parts[2]):
                    return self.send_error(404)
                d = server._dir(parts[1])
                p = os.path.join(d, parts[2]) if d else None
                if not p or not os.path.isfile(p):
                    return self.send_error(404)
                self.send_response(200)
                self.send_header('Content-Type', 'application/octet-stream')
                self.send_header('Content-Length', str(os.path.getsize(p)))
                self.end_headers()
                with open(p, 'rb') as fh:
                    for chunk in iter(lambda: fh.read(1 << 20), b''):
                        self.wfile.write(chunk)

            def log_message(self, *args):
                pass

        try:
            self.httpd = ThreadingHTTPServer((self.http_bind, self.http_port), Handler)
        except OSError as exc:
            self.get_logger().warn('HTTP transfer disabled (%s); using the chunk service only' % exc)
            self.http_port = 0
            return
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        # addresses the laptop may reach us on (all IPv4 interfaces except loopback)
        hosts = set()
        try:
            for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                hosts.add(info[4][0])
        except OSError:
            pass
        try:
            import fcntl
            import struct
            for _, ifname in socket.if_nameindex():
                try:
                    s_ = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    ip = fcntl.ioctl(s_.fileno(), 0x8915, struct.pack('256s', ifname[:15].encode()))[20:24]
                    hosts.add(socket.inet_ntoa(ip))
                except OSError:
                    pass
        except Exception:
            pass
        self.urls_hosts = sorted(h for h in hosts if not h.startswith('127.') and not h.startswith('172.17.'))
        if self.http_bind not in ('0.0.0.0', ''):
            self.urls_hosts = [self.http_bind]

    def _dir(self, name):
        if not SAFE.match(name) or name.startswith('.'):
            return None
        d = os.path.join(self.root, name)
        return d if os.path.isdir(d) else None

    def on_list(self, req, res):
        if not req.name:
            if os.path.isdir(self.root):
                res.names = sorted(n for n in os.listdir(self.root)
                                   if not n.startswith('.') and os.path.isdir(os.path.join(self.root, n)))
            res.success = True
            return res
        d = self._dir(req.name)
        if d is None:
            res.success, res.message = False, 'no map named "%s" on the Jetson' % req.name
            return res
        for f in sorted(os.listdir(d)):
            p = os.path.join(d, f)
            if os.path.isfile(p):
                res.names.append(f)
                res.sizes.append(os.path.getsize(p))
                res.sha256.append(sha256(p))
        if self.http_port:
            res.http_urls = ['http://%s:%d/maps/%s/' % (h, self.http_port, req.name) for h in self.urls_hosts]
        res.success = True
        return res

    def on_chunk(self, req, res):
        d = self._dir(req.name)
        if d is None or not SAFE.match(req.file):
            res.success, res.message = False, 'unknown map or file'
            return res
        p = os.path.join(d, req.file)
        if not os.path.isfile(p):
            res.success, res.message = False, 'no such file'
            return res
        res.total_size = os.path.getsize(p)
        with open(p, 'rb') as fh:
            fh.seek(req.offset)
            data = fh.read(min(req.max_bytes or 262144, 1 << 20))
        res.data = data
        res.eof = req.offset + len(data) >= res.total_size
        res.success = True
        return res

    def on_confirm(self, req, res):
        d = self._dir(req.name)
        if d is None:
            res.success, res.message = False, 'unknown map'
            return res
        for f, digest in zip(req.files, req.sha256):
            p = os.path.join(d, f)
            if not SAFE.match(f) or not os.path.isfile(p) or sha256(p) != digest:
                res.success, res.message = False, 'checksum mismatch for %s' % f
                return res
        self.pub.publish(String(data=req.name))
        res.success, res.message = True, 'transfer of "%s" confirmed' % req.name
        self.get_logger().info(res.message)
        return res


def main():
    rclpy.init()
    try:
        rclpy.spin(MapTransferServer())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
