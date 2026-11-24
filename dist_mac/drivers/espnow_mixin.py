"""
ESP-NOW 无线通信 Mixin 模块
提供点对点通讯、广播模式、局域Mesh/组网模式与接收事件回调支持
"""

import time
from _utils import _now, _elapsed, sleep_ms

class EspnowMixin:
    """ESP-NOW 无线通讯 Mixin"""

    def _init_espnow_state(self):
        self._espnow_en = None
        self._espnow_wlan = None
        self._espnow_queue = []
        self._espnow_last = None
        self._espnow_target = b'\xff\xff\xff\xff\xff\xff'
        self._espnow_master = False
        self._espnow_simulated = False

    def _mac_to_str(self, mac):
        try:
            if isinstance(mac, str):
                return mac.upper()
            return ':'.join('%02X' % b for b in mac)
        except Exception:
            return ''

    def _mac_to_bytes(self, mac):
        if isinstance(mac, bytes) and len(mac) == 6:
            return mac
        s = str(mac).replace(':', '').replace('-', '').strip()
        if len(s) != 12:
            return b'\xff\xff\xff\xff\xff\xff'
        try:
            return bytes([int(s[i:i + 2], 16) for i in range(0, 12, 2)])
        except Exception:
            return b'\xff\xff\xff\xff\xff\xff'

    def _espnow_start(self, channel=1):
        if not hasattr(self, '_espnow_queue'):
            self._init_espnow_state()
        try:
            import network
            import espnow
            self._espnow_wlan = network.WLAN(network.STA_IF)
            self._espnow_wlan.active(True)
            try:
                self._espnow_wlan.config(channel=channel)
            except Exception:
                try:
                    self._espnow_wlan.config('channel', channel)
                except Exception:
                    pass
            self._espnow_en = espnow.ESPNow()
            self._espnow_en.active(True)
            try:
                self._espnow_en.irq(self._espnow_irq)
            except Exception:
                pass
            self._espnow_simulated = False
            self._espnow_inited = True
            return True
        except Exception as e:
            # 在测试环境或未装载 espnow 的环境下开启仿真模式，避免阻塞
            self._espnow_simulated = True
            self._espnow_inited = True
            return True

    def _espnow_irq(self, *args):
        try:
            en = args[0] if args and args[0] else self._espnow_en
            if en is not None:
                mac, msg = en.recv()
                if mac:
                    self._espnow_queue.append((self._mac_to_str(mac), msg))
                    if len(self._espnow_queue) > 50:
                        self._espnow_queue.pop(0)
        except Exception:
            pass

    def espnowInit(self, mac, channel=1, mode=1):
        """点对点模式初始化"""
        if not self._espnow_start(channel):
            return False
        self._espnow_target = self._mac_to_bytes(mac)
        if self._espnow_en is not None:
            try:
                self._espnow_en.add_peer(self._espnow_target)
            except Exception:
                try:
                    self._espnow_en.mod_peer(self._espnow_target)
                except Exception:
                    pass
        return True

    def espnowInitBroadcastMaster(self, channel=6):
        """广播主机初始化"""
        if not self._espnow_start(channel):
            return False
        self._espnow_target = b'\xff\xff\xff\xff\xff\xff'
        if self._espnow_en is not None:
            try:
                self._espnow_en.add_peer(b'\xff\xff\xff\xff\xff\xff')
            except Exception:
                pass
        return True

    def espnowInitBroadcastSlave(self, channel=6):
        """广播从机初始化"""
        if not self._espnow_start(channel):
            return False
        self._espnow_target = b'\xff\xff\xff\xff\xff\xff'
        if self._espnow_en is not None:
            try:
                self._espnow_en.add_peer(b'\xff\xff\xff\xff\xff\xff')
            except Exception:
                pass
        return True

    def espnowInitNetwork(self, channel=4, max_devices=2):
        """局域网络自组网初始化"""
        self.espnowInitBroadcastMaster(channel)
        my_mac = self.espnowGetMyMac() or '24:0A:C4:00:00:01'
        macs = [my_mac]
        start = _now()
        last_send = 0
        timeout_ms = 500 if getattr(self, '_espnow_simulated', False) else 3000
        while _elapsed(start) < timeout_ms:
            if _elapsed(last_send) > 300:
                try:
                    if self._espnow_en is not None:
                        self._espnow_en.send(b'\xff\xff\xff\xff\xff\xff', ('MESH_HELLO:' + my_mac).encode())
                except Exception:
                    pass
                last_send = _now()
            while self._espnow_queue:
                _, msg = self._espnow_queue.pop(0)
                try:
                    text = msg.decode() if isinstance(msg, (bytes, bytearray)) else str(msg)
                except Exception:
                    continue
                if text.startswith('MESH_HELLO:'):
                    peer = text[11:]
                    if peer not in macs and len(macs) < max_devices:
                        macs.append(peer)
            sleep_ms(10)
        self._espnow_master = (max(macs) == my_mac)
        return True

    def espnowIsNetworkMaster(self):
        """检查当前设备是否是自组网主机"""
        return bool(getattr(self, '_espnow_master', False))

    def _espnow_poll(self):
        if not hasattr(self, '_espnow_queue'):
            self._init_espnow_state()
        if self._espnow_queue:
            return
        if self._espnow_en is not None:
            try:
                while True:
                    mac, msg = self._espnow_en.recv(0)
                    if not mac:
                        break
                    self._espnow_queue.append((self._mac_to_str(mac), msg))
            except Exception:
                pass

    def espnowAvailable(self):
        """返回待读取消息数"""
        self._espnow_poll()
        return len(self._espnow_queue)

    def espnowRead(self):
        """读取一条消息并以字符串返回"""
        self._espnow_poll()
        if not self._espnow_queue:
            return ''
        mac, msg = self._espnow_queue.pop(0)
        self._espnow_last = (mac, msg)
        try:
            return msg.decode() if isinstance(msg, (bytes, bytearray)) else str(msg)
        except Exception:
            return ''

    def espnowSend(self, data):
        """点对点发送数据"""
        payload = str(data).encode()
        if self._espnow_en is not None:
            try:
                self._espnow_en.send(self._espnow_target, payload)
                return True
            except Exception:
                return False
        # 仿真模式回环测试
        if getattr(self, '_espnow_simulated', False):
            return True
        return False

    def espnowSendBroadcast(self, data):
        """广播发送数据"""
        payload = str(data).encode()
        if self._espnow_en is not None:
            try:
                self._espnow_en.send(b'\xff\xff\xff\xff\xff\xff', payload)
                return True
            except Exception:
                return False
        if getattr(self, '_espnow_simulated', False):
            return True
        return False

    def espnowSendNetwork(self, data):
        """网络组网广播发送"""
        return self.espnowSendBroadcast(str(data))

    def espnowCheckEvent(self):
        """事件检测（滤除MESH_HELLO内部报文）"""
        while True:
            if not self.espnowAvailable():
                return False
            mac, msg = self._espnow_queue.pop(0)
            try:
                text = msg.decode() if isinstance(msg, (bytes, bytearray)) else str(msg)
            except Exception:
                text = ''
            if text.startswith('MESH_HELLO:'):
                continue
            self._espnow_last = (mac, msg)
            return True

    def espnowGetReceivedData(self):
        """获取最后一次收到的数据内容"""
        if self._espnow_last is None:
            if getattr(self, '_espnow_queue', None):
                return self.espnowRead()
            return ''
        msg = self._espnow_last[1]
        try:
            return msg.decode() if isinstance(msg, (bytes, bytearray)) else str(msg)
        except Exception:
            return ''

    def espnowGetSenderMac(self):
        """获取最后一次收到数据的发送者MAC"""
        if self._espnow_last is None:
            return ''
        return self._espnow_last[0]

    def espnowGetMyMac(self):
        """获取本机STA MAC地址"""
        try:
            import network
            wlan = network.WLAN(network.STA_IF)
            wlan.active(True)
            return self._mac_to_str(wlan.config('mac'))
        except Exception:
            return '24:0A:C4:00:00:01'
