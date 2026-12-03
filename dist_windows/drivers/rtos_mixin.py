"""
FreeRTOS 多任务与并发同步 Mixin 模块
提供微线程任务创建、互斥锁、计数信号量、消息队列与软件定时器
"""

import time
from _utils import _now, _elapsed, sleep_ms

try:
    import _thread
except ImportError:
    _thread = None

class RtosMixin:
    """FreeRTOS 多任务 Mixin"""

    def _init_rtos_state(self):
        self._rtos_gen = getattr(self, '_rtos_gen', 0) + 1
        self._tasks = {}
        self._mutex = {}
        self._sem = {}
        self._queue = {}
        self._timers = {}

    def _deinit_rtos_state(self):
        """停止并标记退出本实例名下全部软件定时器，清理后台任务状态。"""
        self._rtos_gen = getattr(self, '_rtos_gen', 0) + 1
        timers = getattr(self, '_timers', None)
        if isinstance(timers, dict):
            for t in timers.values():
                if isinstance(t, dict):
                    t['run'] = False
                    t['_alive'] = False
            timers.clear()
        tasks = getattr(self, '_tasks', None)
        if isinstance(tasks, dict):
            tasks.clear()

    def taskStart(self, fn, name='task', priority=1, core='tskNO_AFFINITY'):
        """启动新线程任务"""
        if not hasattr(self, '_tasks'):
            self._init_rtos_state()
        if not _thread:
            print('[RTOS] _thread not available')
            return False
        try:
            _thread.start_new_thread(fn, ())
            self._tasks[name] = fn
            return True
        except Exception as e:
            print('[RTOS] task start failed:', e)
            return False

    def taskStopCurrent(self):
        """退出当前任务线程"""
        raise SystemExit

    def mutexCreate(self, name):
        """创建互斥锁"""
        if not hasattr(self, '_mutex'):
            self._init_rtos_state()
        if _thread:
            self._mutex[name] = _thread.allocate_lock()
        else:
            self._mutex[name] = None

    def mutexTake(self, name, timeout=-1):
        """获取互斥锁（支持超时，毫秒）"""
        if not hasattr(self, '_mutex'):
            self._init_rtos_state()
        lock = self._mutex.get(name)
        if lock is None:
            return True
        if timeout < 0:
            return lock.acquire()
        start = _now()
        while _elapsed(start) < timeout:
            if lock.acquire(False):
                return True
            sleep_ms(1)
        return False

    def mutexGive(self, name):
        """释放互斥锁"""
        if not hasattr(self, '_mutex'):
            self._init_rtos_state()
        lock = self._mutex.get(name)
        if lock is None:
            return
        try:
            lock.release()
        except Exception:
            pass

    def semCreate(self, name, max_count=10, init=0):
        """创建计数信号量"""
        if not hasattr(self, '_sem'):
            self._init_rtos_state()
        self._sem[name] = {
            'n': int(init),
            'max': int(max_count),
            'lock': _thread.allocate_lock() if _thread else None
        }

    def semGive(self, name):
        """释放信号量 (+1)"""
        if not hasattr(self, '_sem'):
            self._init_rtos_state()
        sem = self._sem.get(name)
        if sem is None:
            return
        if sem['n'] < sem['max']:
            sem['n'] += 1

    def semTake(self, name, timeout=-1):
        """获取信号量 (-1)，支持超时"""
        if not hasattr(self, '_sem'):
            self._init_rtos_state()
        sem = self._sem.get(name)
        if sem is None:
            return False
        start = _now()
        while True:
            if sem['n'] > 0:
                sem['n'] -= 1
                return True
            if timeout >= 0 and _elapsed(start) >= timeout:
                return False
            sleep_ms(1)

    def queueCreate(self, name, length=5):
        """创建消息队列"""
        if not hasattr(self, '_queue'):
            self._init_rtos_state()
        self._queue[name] = {
            'items': [],
            'len': max(1, int(length))
        }

    def queueSend(self, name, data, timeout=0):
        """向队列发送数据，支持超时"""
        if not hasattr(self, '_queue'):
            self._init_rtos_state()
        q = self._queue.get(name)
        if q is None:
            return False
        start = _now()
        while True:
            if len(q['items']) < q['len']:
                q['items'].append(data)
                return True
            if timeout >= 0 and _elapsed(start) >= timeout:
                return False
            sleep_ms(1)

    def queueReceive(self, name, timeout=-1):
        """从队列接收数据，支持超时"""
        if not hasattr(self, '_queue'):
            self._init_rtos_state()
        q = self._queue.get(name)
        if q is None:
            return 0
        start = _now()
        while True:
            if q['items']:
                return q['items'].pop(0)
            if timeout >= 0 and _elapsed(start) >= timeout:
                return 0
            sleep_ms(1)

    def timerCreate(self, name, period=1000, autoreload=True, callback=None):
        """创建软件定时器"""
        if not hasattr(self, '_timers'):
            self._init_rtos_state()
        self._timers[name] = {
            'period': int(period),
            'auto': bool(autoreload),
            'cb': callback,
            'run': False,
            'started': False,
            '_alive': True,
            '_gen': getattr(self, '_rtos_gen', 0),
        }

    def timerControl(self, name, action):
        """控制软件定时器 (start / stop / reset)"""
        if not hasattr(self, '_timers'):
            self._init_rtos_state()
        t = self._timers.get(name)
        if t is None:
            return
        if action == 'stop':
            t['run'] = False
            return
        if action == 'reset':
            t['run'] = False
            sleep_ms(1)
        t['_alive'] = True
        t['run'] = True
        if not t['started'] and _thread and t['cb']:
            t['started'] = True
            _thread.start_new_thread(self._timerLoop, (name, t))

    def _timerLoop(self, name, timer_ref=None):
        t = timer_ref if timer_ref is not None else self._timers.get(name)
        if t is None:
            return
        period = t['period']
        if period < 1:
            period = 1
        my_gen = t.get('_gen', getattr(self, '_rtos_gen', 0))
        while t.get('_alive', True) and getattr(self, '_rtos_gen', 0) == my_gen:
            while t['run'] and t.get('_alive', True) and getattr(self, '_rtos_gen', 0) == my_gen:
                sleep_ms(period)
                if t['run'] and t.get('_alive', True) and t['cb']:
                    try:
                        t['cb']()
                    except Exception:
                        pass
                if not t['auto']:
                    t['run'] = False
            sleep_ms(10)
