"""
GNSS 串口网络流模块

复用根目录单文件桥接脚本 gnss_bridge 中的解析器与流管理器，
确保 Flask 服务端直连与本地桥接代理逻辑完全一致。
"""
from gnss_bridge import (
    GnssStreamManager,
    novatel_crc32,
    parse_bestposa,
    parse_gnss_sentence,
    parse_gpgga,
)

__all__ = [
    'novatel_crc32',
    'parse_gpgga',
    'parse_bestposa',
    'parse_gnss_sentence',
    'GnssStreamManager',
]
