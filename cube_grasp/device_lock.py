# SPDX-License-Identifier: MulanPSL-2.0
"""Cooperative exclusive lock with a persistent unresolved-session latch.

It only coordinates programs using this exact file, does not stop motion, and
cannot prove physical safety. An OS or user can still remove the latch file.
"""
import fcntl
import os
from pathlib import Path

class DeviceLock:
    def __init__(self,path): self.path=Path(path); self.fd=None
    def _open_locked(self):
        fd=os.open(self.path,os.O_CREAT|os.O_RDWR|getattr(os,'O_NOFOLLOW',0),0o600)
        try: fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BaseException:
            os.close(fd);raise
        return fd
    def acquire(self):
        if self.fd is not None: raise RuntimeError('already held')
        fd=self._open_locked()
        try:
            os.lseek(fd,0,os.SEEK_SET)
            if os.read(fd,1024): raise RuntimeError('prior session unresolved; manual recovery required')
            os.lseek(fd,0,os.SEEK_SET);os.write(fd,b'unresolved\n');os.fsync(fd)
        except BaseException:
            fcntl.flock(fd,fcntl.LOCK_UN);os.close(fd);raise
        self.fd=fd
    def release(self):
        if self.fd is None: raise RuntimeError('not held')
        fd=self.fd
        # Clear only after the caller has established a safe workspace.
        os.ftruncate(fd,0);os.fsync(fd)
        self.fd=None
        try: fcntl.flock(fd,fcntl.LOCK_UN)
        finally: os.close(fd)
    def clear_stale_after_manual_recovery(self, *, operator_confirmed=False):
        if operator_confirmed is not True: raise ValueError('manual recovery confirmation required')
        if self.fd is not None: raise RuntimeError('lock is currently held')
        fd=self._open_locked()
        try: os.ftruncate(fd,0);os.fsync(fd)
        finally:
            fcntl.flock(fd,fcntl.LOCK_UN);os.close(fd)
