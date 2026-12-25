# SPDX-License-Identifier: MulanPSL-2.0
"""Manual recovery only; never sends a device command or starts a provider."""
import sys
from pathlib import Path
from cube_grasp.device_lock import DeviceLock

def main():
    if not sys.stdin.isatty(): raise RuntimeError('manual terminal required')
    print('Run this only after confirming on site that the device has stopped, the cube is supported and the arm and hand are safe.')
    if input('Type RECOVER to confirm: ').strip()!='RECOVER':
        print('Cancelled');return
    DeviceLock(Path.home()/'d1_edu_deploy/d1_grasp.lock').clear_stale_after_manual_recovery(operator_confirmed=True)
    print('Unfinished-session marker cleared; this does not prove the device is safe.')
if __name__=='__main__':main()
