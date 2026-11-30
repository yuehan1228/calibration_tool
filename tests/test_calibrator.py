import os
import tempfile
import numpy as np
import pytest

from app import app
from core.calibrator import compute_posture_params
from core.transform import compute_local_axis_matrix


def _write_local_csv(path, ant_names, slewing=True):
    """生成回转（XY 圆）或俯仰（XZ 圆）局部坐标 CSV"""
    cols = []
    for ant in ant_names:
        cols.extend([f'{ant}_x', f'{ant}_y', f'{ant}_z'])

    angles = np.linspace(0, np.pi * 1.2, 12)
    rows = [','.join(cols)]
    for a in angles:
        vals = []
        for idx, _ in enumerate(ant_names):
            r = 5.0 + idx * 1.5
            if slewing:
                x = 10.0 + r * np.cos(a)
                y = 20.0 + r * np.sin(a)
                z = 15.0 + idx * 0.5
            else:
                x = 10.0 + r * np.cos(a)
                y = 20.0 + idx * 1.0
                z = 3.0 + r * np.sin(a)
            vals.extend([f'{x:.6f}', f'{y:.6f}', f'{z:.6f}'])
        rows.append(','.join(vals))

    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(rows) + '\n')


def test_calibrator_single_and_many_antennas_local():
    """测试单天线 (Ant1) 与超过4个天线 (Ant1~Ant6) 的姿态标定"""
    with tempfile.TemporaryDirectory() as tmpdir:
        # 1. 单天线场景
        s1 = os.path.join(tmpdir, 's1.csv')
        l1 = os.path.join(tmpdir, 'l1.csv')
        _write_local_csv(s1, ['Ant1'], slewing=True)
        _write_local_csv(l1, ['Ant1'], slewing=False)

        res1 = compute_posture_params(s1, l1, xy_ant='Ant1', z_ants=['Ant1'], gnss_format='local')
        assert np.isclose(res1['rot_center']['x'], 10.0, atol=1e-4)
        assert np.isclose(res1['rot_center']['y'], 20.0, atol=1e-4)
        assert np.isclose(res1['rot_center']['z'], 3.0, atol=1e-4)
        assert np.isclose(res1['radius'], 5.0, atol=1e-4)

        # 2. 6 个天线场景（Ant5, Ant6）
        ants6 = [f'Ant{i}' for i in range(1, 7)]
        s6 = os.path.join(tmpdir, 's6.csv')
        l6 = os.path.join(tmpdir, 'l6.csv')
        _write_local_csv(s6, ants6, slewing=True)
        _write_local_csv(l6, ants6, slewing=False)

        res6 = compute_posture_params(s6, l6, xy_ant='Ant5', z_ants=['Ant5', 'Ant6'], gnss_format='local')
        assert np.isclose(res6['rot_center']['x'], 10.0, atol=1e-4)
        assert np.isclose(res6['rot_center']['y'], 20.0, atol=1e-4)
        assert np.isclose(res6['rot_center']['z'], 3.0, atol=1e-4)
        assert np.isclose(res6['radius'], 5.0 + 4 * 1.5, atol=1e-4)


def test_calibrator_wgs84_and_error_handling():
    """测试经纬度多天线标定与非法输入报错"""
    T = compute_local_axis_matrix(
        (30.0, 120.0, 5.0),
        (30.0, 120.0, 5.0),
        (30.0005, 120.0, 5.0),
        (30.0, 120.0, 15.0),
        undo=11.9,
    )

    with tempfile.TemporaryDirectory() as tmpdir:
        bad_csv = os.path.join(tmpdir, 'bad.csv')
        with open(bad_csv, 'w', encoding='utf-8') as f:
            f.write('Ant1_lat,Ant1_lon,Ant1_alt\n95.0,120.0,10.0\n30.0,120.0,10.0\n30.1,120.1,10.0\n')

        with pytest.raises(ValueError, match='无效的经纬度'):
            compute_posture_params(bad_csv, bad_csv, xy_ant='Ant1', z_ants=['Ant1'], gnss_format='wgs84', T=T)

        s1 = os.path.join(tmpdir, 's1.csv')
        _write_local_csv(s1, ['Ant1'], slewing=True)
        with pytest.raises(ValueError, match='Ant2 不存在'):
            compute_posture_params(s1, s1, xy_ant='Ant2', z_ants=['Ant1'], gnss_format='local')


def test_pages_generic_title_and_antenna_count_selector():
    """验证三个页面均使用通用标题“标定工具”，且姿态标定页支持自选天线数量"""
    client = app.test_client()
    for route in ['/', '/local_axis_setup', '/posture_calib']:
        resp = client.get(route)
        assert resp.status_code == 200
        html = resp.get_data(as_text=True)
        assert '<title>标定工具</title>' in html
        assert '<h1>标定工具</h1>' in html
        assert '装船机标定' not in html

    posture_html = client.get('/posture_calib').get_data(as_text=True)
    assert 'id="antenna_count"' in posture_html
    assert '固定端右侧' not in posture_html
    assert '顶部天线</option>' not in posture_html
    assert posture_html.index('<h2>天线选择</h2>') < posture_html.index('<h2>数据格式</h2>')
