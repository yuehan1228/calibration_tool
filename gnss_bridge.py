#!/usr/bin/env python3
"""
GNSS 串口服务器 TCP/UDP 本地桥接代理与报文解析器（零第三方依赖）

用于在 Render 等云端部署场景下，从现场操作员本机代理局域网内的串口服务器
（TCP 客户端 / UDP 监听 / TCP 服务端），供网页弹窗实时读取、暂停并解析
$GPGGA / #BESTPOSA 报文。

默认仅监听 127.0.0.1:18765，并附加 CORS 与 Chrome Private Network Access 响应头。
"""
import argparse
import collections
import datetime
import http.server
import json
import math
import re
import socket
import sys
import threading
import urllib.parse


_GGA_HEADER_RE = re.compile(r'^\$[A-Z]{2}GGA$')
_GGA_QUALITY_MAP = {
    0: '无效解',
    1: '单点定位',
    2: '差分定位',
    4: 'RTK固定解',
    5: 'RTK浮点解',
    6: '惯导推算',
}
_BESTPOS_FIXED_TYPES = {'NARROW_INT', 'L1_INT', 'WIDE_INT', 'INS_RTKFIXED'}
_BESTPOS_FLOAT_TYPES = {'NARROW_FLOAT', 'L1_FLOAT', 'IONOFREE_FLOAT', 'INS_RTKFLOAT'}


def novatel_crc32(data: bytes) -> int:
    """计算 NovAtel ASCII/Binary 标准 32 位 CRC校验值"""
    crc = 0
    for byte in data:
        temp = (crc ^ byte) & 0xFF
        for _ in range(8):
            temp = (temp >> 1) ^ 0xEDB88320 if (temp & 1) else (temp >> 1)
        crc = ((crc >> 8) & 0x00FFFFFF) ^ temp
    return crc & 0xFFFFFFFF


def _nmea_dm_to_deg(raw_val: str, hemi: str, is_lon: bool = False):
    """将 NMEA ddmm.mmmm / dddmm.mmmm 转换为十进制度"""
    if not raw_val or not hemi:
        return None
    dot_idx = raw_val.find('.')
    if dot_idx < 0:
        dot_idx = len(raw_val)
    if dot_idx < 3:
        return None
    deg_part = int(raw_val[:dot_idx - 2])
    min_part = float(raw_val[dot_idx - 2:])
    deg = deg_part + min_part / 60.0
    hemi_u = hemi.strip().upper()
    if is_lon:
        if hemi_u not in ('E', 'W'):
            return None
        if hemi_u == 'W':
            deg = -deg
    else:
        if hemi_u not in ('N', 'S'):
            return None
        if hemi_u == 'S':
            deg = -deg
    return deg


def parse_gpgga(line: str):
    """
    解析 $GPGGA / $GNGGA / $BDGGA 等 NMEA GGA 报文。

    Returns:
        dict 或 None（校验失败或格式不匹配时返回 None）
    """
    if not line:
        return None
    idx = line.find('$')
    if idx < 0:
        return None
    sentence = line[idx:].strip()

    if '*' in sentence:
        body, cks_str = sentence[1:].split('*', 1)
        cks_str = cks_str.strip()[:2]
        if len(cks_str) != 2:
            return None
        try:
            expected_cks = int(cks_str, 16)
        except ValueError:
            return None
        actual_cks = 0
        for ch in body:
            actual_cks ^= ord(ch)
        if actual_cks != expected_cks:
            return None
    else:
        body = sentence[1:]

    fields = body.split(',')
    if len(fields) < 12:
        return None
    header = '$' + fields[0].strip().upper()
    if not _GGA_HEADER_RE.match(header):
        return None

    try:
        lat = _nmea_dm_to_deg(fields[2].strip(), fields[3], is_lon=False)
        lon = _nmea_dm_to_deg(fields[4].strip(), fields[5], is_lon=True)
        if lat is None or lon is None:
            return None
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            return None

        quality = int(fields[6]) if fields[6].strip() else 0
        satellites = int(fields[7]) if fields[7].strip() else None
        alt = float(fields[9])
        undo = float(fields[11]) if fields[11].strip() else None
    except (ValueError, IndexError):
        return None

    if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
        return None
    if undo is not None and not math.isfinite(undo):
        return None

    return {
        'msg_type': header.lstrip('$'),
        'lat': lat,
        'lon': lon,
        'alt': alt,
        'undo': undo,
        'quality_label': _GGA_QUALITY_MAP.get(quality, f'质量={quality}'),
        'is_fixed': quality == 4,
        'satellites': satellites,
        'std': None,
    }


def parse_bestposa(line: str):
    """
    解析 NovAtel #BESTPOSA 报文。

    Returns:
        dict 或 None（校验失败或格式不匹配时返回 None）
    """
    if not line:
        return None
    idx = line.find('#')
    if idx < 0:
        return None
    sentence = line[idx:].strip()

    if '*' in sentence:
        body_with_hdr, crc_hex = sentence[1:].split('*', 1)
        crc_hex = crc_hex.strip()[:8]
        if len(crc_hex) != 8:
            return None
        try:
            expected_crc = int(crc_hex, 16)
        except ValueError:
            return None
        actual_crc = novatel_crc32(body_with_hdr.encode('ascii', errors='ignore'))
        if actual_crc != expected_crc:
            return None
    else:
        body_with_hdr = sentence[1:]

    if ';' not in body_with_hdr:
        return None
    hdr_str, data_str = body_with_hdr.split(';', 1)
    hdr_fields = hdr_str.split(',')
    if not hdr_fields or hdr_fields[0].strip().upper() != 'BESTPOSA':
        return None

    fields = data_str.split(',')
    if len(fields) < 6:
        return None

    sol_status = fields[0].strip().upper()
    pos_type = fields[1].strip().upper()
    if sol_status != 'SOL_COMPUTED' or pos_type in ('', 'NONE'):
        return None

    try:
        lat = float(fields[2])
        lon = float(fields[3])
        alt = float(fields[4])
        undo = float(fields[5]) if fields[5].strip() else None
    except ValueError:
        return None

    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return None
    if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
        return None
    if undo is not None and not math.isfinite(undo):
        return None

    std = None
    if len(fields) >= 10 and fields[7].strip() and fields[8].strip() and fields[9].strip():
        try:
            std = [float(fields[7]), float(fields[8]), float(fields[9])]
        except ValueError:
            std = None

    satellites = None
    for sat_idx in (14, 13):
        if len(fields) > sat_idx and fields[sat_idx].strip():
            try:
                satellites = int(fields[sat_idx])
                break
            except ValueError:
                pass

    is_fixed = pos_type in _BESTPOS_FIXED_TYPES
    if is_fixed:
        quality_label = f'RTK固定解({pos_type})'
    elif pos_type in _BESTPOS_FLOAT_TYPES:
        quality_label = f'RTK浮点解({pos_type})'
    else:
        quality_label = pos_type

    return {
        'msg_type': 'BESTPOSA',
        'lat': lat,
        'lon': lon,
        'alt': alt,
        'undo': undo,
        'quality_label': quality_label,
        'is_fixed': is_fixed,
        'satellites': satellites,
        'std': std,
    }


def parse_gnss_sentence(line: str):
    """自动识别并解析 $..GGA 与 #BESTPOSA 报文"""
    if not line or not isinstance(line, str):
        return None
    if 'GGA' in line.upper() and '$' in line:
        res = parse_gpgga(line)
        if res is not None:
            return res
    if 'BESTPOSA' in line.upper() and '#' in line:
        res = parse_bestposa(line)
        if res is not None:
            return res
    return None


class GnssStreamManager:
    """线程安全的 TCP/UDP 串口流管理器与环形报文缓冲区"""

    VALID_PROTOCOLS = {'tcp_client', 'udp', 'tcp_server'}

    def __init__(self, maxlen: int = 500):
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = None
        self._client_sock = None
        self._buffer = collections.deque(maxlen=maxlen)
        self._seq = 0
        self._parsed_count = 0
        self._connected = False
        self._protocol = None
        self._host = ''
        self._port = None
        self._error = None

    def connect(self, protocol: str, host: str, port: int):
        """建立 TCP 客户端 / UDP 监听 / TCP 服务端连接"""
        if protocol not in self.VALID_PROTOCOLS:
            raise ValueError(f"不支持的协议: {protocol}，可选 tcp_client / udp / tcp_server")
        try:
            port_num = int(port)
        except (TypeError, ValueError):
            raise ValueError("端口号必须为整数")
        if not (1 <= port_num <= 65535):
            raise ValueError("端口号必须在 1~65535 之间")

        host_str = (host or '').strip()
        if protocol == 'tcp_client' and not host_str:
            raise ValueError("TCP 客户端模式需要填写串口服务器 IP 地址")
        if protocol in ('udp', 'tcp_server') and not host_str:
            host_str = '0.0.0.0'

        # 先释放旧连接
        self.disconnect()

        sock = None
        try:
            if protocol == 'tcp_client':
                sock = socket.create_connection((host_str, port_num), timeout=5.0)
                sock.settimeout(0.5)
            elif protocol == 'udp':
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind((host_str, port_num))
                sock.settimeout(0.5)
            else:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind((host_str, port_num))
                sock.listen(1)
                sock.settimeout(0.5)
        except OSError as exc:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
            raise ConnectionError(f"连接/监听 {host_str}:{port_num} 失败: {exc}")

        with self._lock:
            self._stop_event.clear()
            self._sock = sock
            self._client_sock = None
            self._connected = True
            self._protocol = protocol
            self._host = host_str
            self._port = port_num
            self._error = None
            worker = threading.Thread(
                target=self._reader_loop,
                args=(protocol, sock),
                daemon=True,
                name=f"gnss-{protocol}-{port_num}",
            )
            self._thread = worker
            worker.start()

        return self.get_status()

    def disconnect(self):
        """断开当前连接并清理 Socket 与后台线程"""
        with self._lock:
            self._stop_event.set()
            sock = self._sock
            client_sock = self._client_sock
            thread = self._thread
            self._sock = None
            self._client_sock = None
            self._thread = None
            self._connected = False

        for s in (client_sock, sock):
            if s is not None:
                try:
                    s.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    s.close()
                except OSError:
                    pass

        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)

        return self.get_status()

    def clear(self):
        """清空当前内存缓冲区"""
        with self._lock:
            self._buffer.clear()
        return self.get_status()

    def get_status(self):
        """获取当前连接状态快照"""
        with self._lock:
            return {
                'connected': self._connected,
                'protocol': self._protocol,
                'host': self._host,
                'port': self._port,
                'error': self._error,
                'latest_seq': self._seq,
                'buffer_size': len(self._buffer),
                'parsed_count': self._parsed_count,
            }

    def poll(self, after_seq: int = 0):
        """拉取 seq > after_seq 的增量报文"""
        with self._lock:
            items = [item for item in self._buffer if item['seq'] > after_seq]
            return {
                'connected': self._connected,
                'protocol': self._protocol,
                'host': self._host,
                'port': self._port,
                'error': self._error,
                'latest_seq': self._seq,
                'buffer_size': len(self._buffer),
                'parsed_count': self._parsed_count,
                'items': items,
            }

    def _append_line(self, raw_line: str):
        text = raw_line.strip()
        if not text:
            return
        parsed = parse_gnss_sentence(text)
        ts = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        with self._lock:
            self._seq += 1
            if parsed is not None:
                self._parsed_count += 1
            self._buffer.append({
                'seq': self._seq,
                'timestamp': ts,
                'raw': text,
                'parsed': parsed,
            })

    def _reader_loop(self, protocol: str, sock: socket.socket):
        pending = ''
        try:
            if protocol == 'tcp_client':
                pending = self._read_stream_socket(sock, pending)
                if not self._stop_event.is_set():
                    with self._lock:
                        self._error = '串口服务器已主动断开连接'
            elif protocol == 'udp':
                while not self._stop_event.is_set():
                    try:
                        data, _ = sock.recvfrom(65535)
                    except socket.timeout:
                        continue
                    text = data.decode('utf-8', errors='replace')
                    for line in text.splitlines():
                        self._append_line(line)
            else:
                # tcp_server：等待客户端连入并读取，客户端断开后继续等待下次连入
                while not self._stop_event.is_set():
                    try:
                        conn, _ = sock.accept()
                    except socket.timeout:
                        continue
                    conn.settimeout(0.5)
                    with self._lock:
                        self._client_sock = conn
                        self._error = None
                    try:
                        pending = self._read_stream_socket(conn, '')
                    finally:
                        with self._lock:
                            if self._client_sock is conn:
                                self._client_sock = None
                        try:
                            conn.close()
                        except OSError:
                            pass
        except OSError as exc:
            if not self._stop_event.is_set():
                with self._lock:
                    self._error = f'连接中断: {exc}'
        finally:
            if pending.strip():
                self._append_line(pending)
            with self._lock:
                if self._sock is sock:
                    self._connected = False
            try:
                sock.close()
            except OSError:
                pass

    def _read_stream_socket(self, conn: socket.socket, pending: str) -> str:
        while not self._stop_event.is_set():
            try:
                chunk = conn.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                break
            pending += chunk.decode('utf-8', errors='replace')
            while '\n' in pending:
                line, pending = pending.split('\n', 1)
                self._append_line(line)
        return pending


def create_bridge_server(listen_host: str = '127.0.0.1', listen_port: int = 18765):
    """创建本地 HTTP 桥接服务器（带 CORS 与 Chrome Private Network Access 支持）"""
    manager = GnssStreamManager()

    class BridgeHandler(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, format, *args):
            # 保持控制台整洁
            pass

        def _send_cors_headers(self):
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', 'Content-Type')
            self.send_header('Access-Control-Allow-Private-Network', 'true')
            self.send_header('Cache-Control', 'no-store')

        def _send_json(self, status_code: int, payload: dict):
            body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
            self.send_response(status_code)
            self._send_cors_headers()
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> dict:
            length = int(self.headers.get('Content-Length', '0') or 0)
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            try:
                data = json.loads(raw.decode('utf-8'))
            except Exception:
                raise ValueError('请求体必须为合法 JSON')
            if not isinstance(data, dict):
                raise ValueError('请求体必须为 JSON 对象')
            return data

        def do_OPTIONS(self):
            self.send_response(204)
            self._send_cors_headers()
            self.send_header('Content-Length', '0')
            self.end_headers()

        def do_GET(self):
            parsed_url = urllib.parse.urlparse(self.path)
            if parsed_url.path == '/api/gnss_stream/health':
                self._send_json(200, {'ok': True, 'mode': 'bridge', **manager.get_status()})
                return
            if parsed_url.path == '/api/gnss_stream/poll':
                qs = urllib.parse.parse_qs(parsed_url.query)
                try:
                    after_seq = int(qs.get('after_seq', ['0'])[0])
                except ValueError:
                    after_seq = 0
                self._send_json(200, manager.poll(after_seq=after_seq))
                return
            self._send_json(404, {'error': '接口不存在'})

        def do_POST(self):
            parsed_url = urllib.parse.urlparse(self.path)
            try:
                if parsed_url.path == '/api/gnss_stream/connect':
                    body = self._read_json_body()
                    status = manager.connect(
                        protocol=body.get('protocol', 'tcp_client'),
                        host=body.get('host', ''),
                        port=body.get('port'),
                    )
                    self._send_json(200, {'success': True, **status})
                    return
                if parsed_url.path == '/api/gnss_stream/disconnect':
                    status = manager.disconnect()
                    self._send_json(200, {'success': True, **status})
                    return
                if parsed_url.path == '/api/gnss_stream/clear':
                    status = manager.clear()
                    self._send_json(200, {'success': True, **status})
                    return
                self._send_json(404, {'error': '接口不存在'})
            except Exception as exc:
                self._send_json(400, {'error': str(exc)})

    server = http.server.ThreadingHTTPServer((listen_host, listen_port), BridgeHandler)
    server.daemon_threads = True
    server.gnss_manager = manager
    return server


def _configure_stdio_utf8():
    """确保在 Windows 非 UTF-8 控制台下输出中文不抛出 UnicodeEncodeError"""
    for stream in (sys.stdout, sys.stderr):
        if stream is not None and hasattr(stream, 'reconfigure'):
            try:
                stream.reconfigure(encoding='utf-8', errors='replace')
            except Exception:
                pass


def main():
    _configure_stdio_utf8()
    parser = argparse.ArgumentParser(description='GNSS 串口服务器 TCP/UDP 本地桥接代理')
    parser.add_argument('--host', default='127.0.0.1', help='监听地址，默认 127.0.0.1')
    parser.add_argument('--port', type=int, default=18765, help='监听端口，默认 18765')
    args = parser.parse_args()

    server = create_bridge_server(args.host, args.port)
    print(f'GNSS 本地桥接代理已启动: http://{args.host}:{args.port}')
    print('请保持本窗口运行，然后回到网页“串口读取”弹窗点击连接即可。按 Ctrl+C 退出。')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\n正在停止桥接代理...')
    finally:
        server.gnss_manager.disconnect()
        server.server_close()


if __name__ == '__main__':
    main()
