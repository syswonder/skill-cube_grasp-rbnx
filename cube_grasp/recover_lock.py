"""Manual recovery only; never sends a device command or starts a provider."""
import sys
from pathlib import Path
from cube_grasp.device_lock import DeviceLock

def main():
    if not sys.stdin.isatty(): raise RuntimeError('manual terminal required')
    print('仅在现场确认设备已停止、方块有支撑且手臂和手处置安全后执行。')
    if input('输入 RECOVER 确认: ').strip()!='RECOVER':
        print('已取消');return
    DeviceLock(Path.home()/'d1_edu_deploy/d1_grasp.lock').clear_stale_after_manual_recovery(operator_confirmed=True)
    print('已清除未完成会话标记；这不证明设备安全。')
if __name__=='__main__':main()
