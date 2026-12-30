from pathlib import Path
import signal
import subprocess
import sys

tools = Path.home() / "ros2_ws" / "tools"
logger = tools / "body_tilt_logger_v1" / "record_tilt.py"
if not logger.is_file():
    sys.exit(f"기존 IMU 기록기를 찾지 못했습니다: {logger}")

proc = subprocess.Popen(
    [sys.executable, "-u", str(logger)],
    stdin=subprocess.DEVNULL,
    start_new_session=True,
)

try:
    print("처음 5초는 정지하세요. READY가 뜨면 주행을 시작하세요.", flush=True)
    input("측정을 마치려면 이 터미널에서 Enter를 누르세요.\n")
except (KeyboardInterrupt, EOFError):
    pass
finally:
    if proc.poll() is None:
        print("기록을 종료하고 결과를 저장합니다. 잠시 기다려 주세요.", flush=True)
        proc.send_signal(signal.SIGINT)
    result = proc.wait()

if result:
    sys.exit(f"기록기가 종료 코드 {result}로 끝났습니다. 위 출력을 확인하세요.")
