import os
import signal
import socket
import sys
import time
from PyQt5 import QtCore

class InterruptHandler(QtCore.QObject):
    def __init__(self,app,window):
        super().__init__();self.app=app;self.window=window;self.interrupted=False;self._last=None;self._warned=set();self._closed=False
        self._read,self._write=socket.socketpair();self._read.setblocking(False);self._write.setblocking(False)
        self._old_handler=signal.getsignal(signal.SIGINT);self._old_wakeup=signal.set_wakeup_fd(self._write.fileno())
        self._noop=lambda *_:None;signal.signal(signal.SIGINT,self._noop)
        self._notifier=QtCore.QSocketNotifier(self._read.fileno(),QtCore.QSocketNotifier.Read,self);self._notifier.activated.connect(self._ready)
    def _processing(self):
        return any(page.worker is not None and page.worker.isRunning() for page in (self.window.camera_page,self.window.lidar_camera_page))
    def _running(self):
        return [page.worker for page in (self.window.camera_page,self.window.lidar_camera_page) if page.worker is not None and page.worker.isRunning()]
    def _ready(self):
        if self._closed:return
        data=bytearray()
        try:
            while True:
                chunk=self._read.recv(4096)
                if not chunk:break
                data.extend(chunk)
        except (BlockingIOError,OSError):pass
        for value in data:
            if value==signal.SIGINT:self._interrupt()
    def _interrupt(self):
        now=time.monotonic()
        if self._last is not None and now-self._last<.5:return
        self._last=now
        if self._processing():
            running=self._running()
            if any(worker in self._warned for worker in running):
                self.window.save();sys.stdout.flush();sys.stderr.flush();os._exit(130);return
            self._warned.update(running);print('Still processing. Press Ctrl+C again to quit without waiting.',file=sys.stderr,flush=True);return
        self.interrupted=True;self.window.close();self.app.exit(130)
    def uninstall(self):
        if self._closed:return
        self._closed=True;self._notifier.setEnabled(False);signal.signal(signal.SIGINT,self._old_handler);signal.set_wakeup_fd(self._old_wakeup)
        self._read.close();self._write.close()

def install_interrupt_handler(app,window):
    return InterruptHandler(app,window)
