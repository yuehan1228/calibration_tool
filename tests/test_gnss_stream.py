import json
import socket
import threading
import time
import urllib.request

from app import app
from core.gnss_stream import (
    GnssStreamManager,
    parse_bestposa,
    parse_gnss_sentence,
    parse_gpgga,
)
from gnss_bridge import create_bridge_server


SAMPLE_GPGGA = (
    '$GPGGA,080934.00,3518.65031091,N,11930.95717031,E,'
    '4,33,1.0,5.6302,M,2.9997,M,01,808*62'
)
SAMPLE_BESTPOSA = (
    '#BESTPOSA,COM1,0,0.0,FINE,2397,288593.000,,,;SOL_COMPUTED,NARROW_INT,'
    '35.31083867,119.51595162,5.640,3.000,WGS84,0.0108,0.0119,0.0264,'
    '"0808",1.0,0.0,47,34,,,,,,*8eab2d01'
)


def test_parse_real_gpgga_sample():
    """验证真实 $GPGGA 样本解析与十进制度转换精度"""
    res = parse_gpgga(SAMPLE_GPGGA)
    assert res is not None
    assert res['msg_type'] == 'GPGGA'
    assert res['is_fixed'] is True
    assert res['quality_label'] == 'RTK固定解'
    assert res['satellites'] == 33
    assert abs(res['lat'] - (35.0 + 18.65031091 / 60.0)) < 1e-11
    assert abs(res['lon'] - (119.0 + 30.95717031 / 60.0)) < 1e-11
    assert abs(res['alt'] - 5.6302) < 1e-6
    assert abs(res['undo'] - 2.9997) < 1e-6


def test_parse_real_bestposa_sample():
    """验证真实 #BESTPOSA 样本 CRC32 校验与字段解析"""
    res = parse_bestposa(SAMPLE_BESTPOSA)
    assert res is not None
    assert res['msg_type'] == 'BESTPOSA'
    assert res['is_fixed'] is True
    assert 'NARROW_INT' in res['quality_label']
    assert abs(res['lat'] - 35.31083867) < 1e-10
    assert abs(res['lon'] - 119.51595162) < 1e-10
    assert abs(res['alt'] - 5.640) < 1e-6
    assert abs(res['undo'] - 3.000) < 1e-6
    assert res['satellites'] == 34
    assert res['std'] == [0.0108, 0.0119, 0.0264]


def test_parse_gnss_edge_cases():
    """验证南纬/西经、坏校验和、无效解及杂帧过滤"""
    # 构造南纬西经 GGA 并计算校验和
    body = 'GNGGA,010203.00,1230.0000,S,04515.0000,W,5,12,1.2,10.5,M,1.5,M,,'
    xor_val = 0
    for ch in body:
        xor_val ^= ord(ch)
    sw_gga = f'${body}*{xor_val:02X}'
    res_sw = parse_gnss_sentence(sw_gga)
    assert res_sw is not None
    assert res_sw['is_fixed'] is False
    assert abs(res_sw['lat'] - (-12.5)) < 1e-9
    assert abs(res_sw['lon'] - (-45.25)) < 1e-9

    # 坏校验和拒绝
    bad_gga = SAMPLE_GPGGA[:-2] + '00'
    assert parse_gpgga(bad_gga) is None

    bad_bestpos = SAMPLE_BESTPOSA[:-8] + 'deadbeef'
    assert parse_bestposa(bad_bestpos) is None

    # 非位置杂帧过滤
    assert parse_gnss_sentence('$GPRMC,080934.00,A,3518.65,N,11930.95,E,0.0,0.0,301126,,,A*70') is None
    assert parse_gnss_sentence('#BESTPOSA,COM1,0,0.0,FINE,2397,288593.000,,,;INSUFFICIENT_OBS,NONE,0,0,0,0,WGS84,0,0,0,"",0,0,0,0,,,,,,') is None


def test_tcp_client_stream_with_split_packets():
    """本机回环模拟 TCP 串口服务器（含半包、粘包），测试断包重组与增量拉取"""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', 0))
    srv.listen(1)
    port = srv.getsockname()[1]

    def server_worker():
        conn, _ = srv.accept()
        with conn:
            part1 = SAMPLE_GPGGA[:25].encode('ascii')
            part2 = (SAMPLE_GPGGA[25:] + '\r\n' + SAMPLE_BESTPOSA + '\r\n').encode('ascii')
            conn.sendall(part1)
            time.sleep(0.05)
            conn.sendall(part2)
            time.sleep(0.15)

    t = threading.Thread(target=server_worker, daemon=True)
    t.start()

    mgr = GnssStreamManager()
    try:
        mgr.connect('tcp_client', '127.0.0.1', port)
        deadline = time.time() + 3.0
        items = []
        while time.time() < deadline:
            res = mgr.poll(0)
            items = res['items']
            if len(items) >= 2:
                break
            time.sleep(0.05)

        assert len(items) == 2
        assert items[0]['parsed']['msg_type'] == 'GPGGA'
        assert items[1]['parsed']['msg_type'] == 'BESTPOSA'

        # 增量拉取 seq > 1 应仅返回第 2 条
        inc = mgr.poll(items[0]['seq'])
        assert len(inc['items']) == 1
        assert inc['items'][0]['seq'] == items[1]['seq']
    finally:
        mgr.disconnect()
        srv.close()
        t.join(timeout=1.0)


def test_udp_and_tcp_server_modes():
    """本机回环测试 UDP 监听模式与 TCP 服务端监听模式"""
    # 1. UDP 模式
    mgr_udp = GnssStreamManager()
    try:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(('127.0.0.1', 0))
        udp_port = probe.getsockname()[1]
        probe.close()

        mgr_udp.connect('udp', '127.0.0.1', udp_port)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender.sendto((SAMPLE_GPGGA + '\n').encode('ascii'), ('127.0.0.1', udp_port))
        sender.close()

        deadline = time.time() + 2.0
        items = []
        while time.time() < deadline:
            items = mgr_udp.poll(0)['items']
            if items:
                break
            time.sleep(0.05)
        assert len(items) == 1
        assert items[0]['parsed']['msg_type'] == 'GPGGA'
    finally:
        mgr_udp.disconnect()

    # 2. TCP 服务端模式
    mgr_srv = GnssStreamManager()
    try:
        probe_tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        probe_tcp.bind(('127.0.0.1', 0))
        tcp_port = probe_tcp.getsockname()[1]
        probe_tcp.close()

        mgr_srv.connect('tcp_server', '127.0.0.1', tcp_port)
        with socket.create_connection(('127.0.0.1', tcp_port), timeout=2.0) as cli:
            cli.sendall((SAMPLE_BESTPOSA + '\r\n').encode('ascii'))
            deadline = time.time() + 2.0
            items = []
            while time.time() < deadline:
                items = mgr_srv.poll(0)['items']
                if items:
                    break
                time.sleep(0.05)
            assert len(items) == 1
            assert items[0]['parsed']['msg_type'] == 'BESTPOSA'
    finally:
        mgr_srv.disconnect()


def test_bridge_http_server_cors_and_pna():
    """测试独立桥接 HTTP 服务的 CORS 与 Chrome PNA 响应头"""
    server = create_bridge_server('127.0.0.1', 0)
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()

    try:
        req_opt = urllib.request.Request(f'http://127.0.0.1:{port}/api/gnss_stream/health', method='OPTIONS')
        with urllib.request.urlopen(req_opt, timeout=2.0) as resp:
            assert resp.status == 204
            assert resp.headers.get('Access-Control-Allow-Origin') == '*'
            assert resp.headers.get('Access-Control-Allow-Private-Network') == 'true'

        with urllib.request.urlopen(f'http://127.0.0.1:{port}/api/gnss_stream/health', timeout=2.0) as resp:
            assert resp.status == 200
            data = json.loads(resp.read().decode('utf-8'))
            assert data['ok'] is True
            assert data['mode'] == 'bridge'
    finally:
        server.shutdown()
        server.gnss_manager.disconnect()
        server.server_close()
        t.join(timeout=1.0)


def test_flask_stream_routes_and_three_pages_integrated():
    """测试 Flask 串口流路由、桥接脚本下载与三个页面挂载情况"""
    client = app.test_client()

    r_health = client.get('/api/gnss_stream/health')
    assert r_health.status_code == 200
    assert r_health.get_json()['ok'] is True

    r_poll = client.get('/api/gnss_stream/poll?after_seq=0')
    assert r_poll.status_code == 200
    assert 'items' in r_poll.get_json()

    r_bad = client.post('/api/gnss_stream/connect', json={'protocol': 'invalid', 'port': 9000})
    assert r_bad.status_code == 400
    assert 'error' in r_bad.get_json()

    r_dl = client.get('/download/gnss_bridge.py')
    assert r_dl.status_code == 200
    assert b'create_bridge_server' in r_dl.data
    r_dl.close()

    r_js = client.get('/static/gnss_stream.js')
    assert r_js.status_code == 200

    for page in ['/', '/local_axis_setup', '/posture_calib']:
        resp = client.get(page)
        assert resp.status_code == 200
        html = resp.get_data(as_text=True)
        assert 'gnss_modal_backdrop' in html
        assert 'gnss_stream.js' in html
