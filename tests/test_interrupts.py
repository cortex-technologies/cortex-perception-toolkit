import io
import os
import selectors
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stderr
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock,patch
from PyQt5 import QtCore,QtWidgets
from cortex_perception.app import install_excepthook
from cortex_perception.interrupts import install_interrupt_handler
from cortex_perception.project import create_project_scaffold,load_project

if QtWidgets.QApplication.instance() is None:QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

ROOT=Path(__file__).resolve().parents[1]
DRIVER=r'''
import os,sys
from PyQt5 import QtCore,QtWidgets
from cortex_perception.app import Window,install_excepthook
from cortex_perception.interrupts import install_interrupt_handler
app=QtWidgets.QApplication([]);app.setApplicationName('Interrupt test');install_excepthook()
window=Window(os.environ['TEST_PROJECT'])
if os.environ.get('TEST_WORKER'):
    class Running:
        def isRunning(self):return True
    window.camera_page.worker=Running()
handler=install_interrupt_handler(app,window);window.show()
if os.environ.get('TEST_DIALOG'):
    def dialog():
        print('DIALOG',flush=True);QtWidgets.QMessageBox.information(window,'Test','Modal dialog')
    QtCore.QTimer.singleShot(100,dialog)
print('READY',flush=True)
code=app.exec_();handler.uninstall();sys.exit(130 if handler.interrupted else code)
'''

class InterruptProcessTests(unittest.TestCase):
    def start(self,root,project,worker=False,dialog=False):
        env=os.environ.copy();home=root/'home';config=root/'config';runtime=root/'run';cache=root/'cache'
        for folder in (home,config,runtime,cache):folder.mkdir()
        os.chmod(runtime,0o700)
        env.update(HOME=str(home),XDG_CONFIG_HOME=str(config),XDG_RUNTIME_DIR=str(runtime),XDG_CACHE_HOME=str(cache),TEST_PROJECT=str(project),PYTHONPATH=str(ROOT/'src'))
        env.pop('TEST_WORKER',None);env.pop('TEST_DIALOG',None)
        if worker:env['TEST_WORKER']='1'
        if dialog:env['TEST_DIALOG']='1'
        proc=subprocess.Popen([sys.executable,'-c',DRIVER],cwd=str(ROOT),env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1,start_new_session=True)
        self.addCleanup(self.stop,proc);self.wait_line(proc,'READY');return proc
    def stop(self,proc):
        if proc.poll() is None:
            try:os.killpg(proc.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            try:proc.wait(timeout=2)
            except subprocess.TimeoutExpired:pass
        for stream in (proc.stdout,proc.stderr):
            try:stream.close()
            except OSError:pass
    def wait_line(self,proc,text,stream=None,timeout=15):
        stream=stream or proc.stdout;lines=[];selector=selectors.DefaultSelector();selector.register(stream,selectors.EVENT_READ);end=time.monotonic()+timeout
        try:
            while time.monotonic()<end:
                if not selector.select(max(0,end-time.monotonic())):break
                line=stream.readline()
                if not line:break
                lines.append(line)
                if text in line:return line
            if proc.poll() is not None:
                rest=proc.stderr.read() if stream is proc.stdout else ''
                self.fail(f'{text!r} not printed; stdout={lines!r}; stderr={rest!r}')
            self.fail(f'{text!r} not printed within {timeout} s; stdout={lines!r}')
        finally:selector.close()
    def wait_exit(self,proc,timeout=5):
        try:return proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:self.fail(f'process did not exit within {timeout} s')
    def interrupt(self,proc):os.killpg(proc.pid,signal.SIGINT)
    def finish(self,proc):
        code=self.wait_exit(proc);out,err=proc.communicate();return code,out,err
    def test_sigint_exits_with_130_and_keeps_the_project_valid(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Interrupt.cortex.json');proc=self.start(root,project);self.interrupt(proc);code,out,err=self.finish(proc)
            self.assertEqual(code,130);self.assertNotIn('Traceback (most recent call last)',err);load_project(project)
    def test_sigint_closes_while_a_modal_dialog_is_open(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Interrupt.cortex.json');proc=self.start(root,project,dialog=True);self.wait_line(proc,'DIALOG');self.interrupt(proc);code,out,err=self.finish(proc)
            self.assertEqual(code,130);self.assertNotIn('Traceback (most recent call last)',err)
    def test_first_sigint_warns_for_a_running_worker_then_second_exits(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Interrupt.cortex.json');proc=self.start(root,project,worker=True);self.interrupt(proc);line=self.wait_line(proc,'Still processing',stream=proc.stderr);self.assertIn('Still processing. Press Ctrl+C again to quit without waiting.',line);self.assertIsNone(proc.poll())
            end=time.monotonic()+.65
            while time.monotonic()<end:time.sleep(.01)
            self.interrupt(proc);code,out,err=self.finish(proc);self.assertEqual(code,130);self.assertNotIn('Traceback (most recent call last)',err)
    def test_two_sigints_50_ms_apart_count_as_one_for_a_running_worker(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Interrupt.cortex.json');proc=self.start(root,project,worker=True);self.interrupt(proc);self.wait_line(proc,'Still processing',stream=proc.stderr);self.interrupt(proc)
            end=time.monotonic()+.25
            while time.monotonic()<end:time.sleep(.01)
            self.assertIsNone(proc.poll())

class InterruptInProcessTests(unittest.TestCase):
    def test_a_new_worker_gets_its_own_warning_after_the_previous_worker_finishes(self):
        class Worker:
            def __init__(self):self.running=True
            def isRunning(self):return self.running
        first=Worker();window=SimpleNamespace(camera_page=SimpleNamespace(worker=first),lidar_camera_page=SimpleNamespace(worker=None),save=MagicMock(),close=MagicMock());handler=install_interrupt_handler(SimpleNamespace(exit=MagicMock()),window);self.addCleanup(handler.uninstall);error=io.StringIO()
        with patch('cortex_perception.interrupts.time.monotonic',side_effect=[0.0,1.0,2.0]),patch('cortex_perception.interrupts.os._exit') as exit_mock,redirect_stderr(error):
            handler._interrupt();exit_mock.assert_not_called()
            first.running=False;second=Worker();window.camera_page.worker=second;handler._interrupt();exit_mock.assert_not_called()
            handler._interrupt()
        exit_mock.assert_called_once_with(130);self.assertEqual(error.getvalue().count('Still processing. Press Ctrl+C again to quit without waiting.'),2);window.save.assert_called_once()
    def test_uninstall_restores_the_handler_and_wakeup_fd(self):
        old_handler=signal.getsignal(signal.SIGINT);old_wakeup=signal.set_wakeup_fd(-1);window=SimpleNamespace(camera_page=SimpleNamespace(worker=None),lidar_camera_page=SimpleNamespace(worker=None))
        handler=install_interrupt_handler(app,window)
        try:
            self.assertIsNot(signal.getsignal(signal.SIGINT),old_handler);handler.uninstall();self.assertEqual(signal.getsignal(signal.SIGINT),old_handler);self.assertEqual(signal.set_wakeup_fd(-1),-1)
        finally:
            if not handler._closed:handler.uninstall()
            signal.set_wakeup_fd(old_wakeup)
    def test_excepthook_keyboard_interrupt_exits_without_a_dialog(self):
        old_hook=sys.excepthook;install_excepthook()
        try:
            with patch('cortex_perception.app.os._exit') as exit_mock,patch.object(QtWidgets.QMessageBox,'critical') as critical,patch('cortex_perception.app.traceback.print_exception') as printed:sys.excepthook(KeyboardInterrupt,KeyboardInterrupt(),None)
            exit_mock.assert_called_once_with(130);critical.assert_not_called();printed.assert_not_called()
        finally:sys.excepthook=old_hook
