"""One native ROS trajectory per lift job; stdin cancellation survives parent exit."""
import json
from pathlib import Path
import queue
import subprocess
import tempfile
import threading
import time


class LiftTrajectoryError(RuntimeError):
    def __init__(self, message, uncertain_motion=False):
        super().__init__(message)
        self.uncertain_motion = uncertain_motion


def run_lift_trajectory(target, speed, stop, update):
    if stop.is_set():
        return {'event': 'finished', 'cancelled': True}
    source = Path(__file__).with_name('ros_lift_trajectory.py').read_text()
    with tempfile.TemporaryFile(mode='w+') as errors:
        process = subprocess.Popen(['docker', 'exec', '-i', 'ex001-sdk_server-1',
            '/opt/xr/setup_env.sh', 'python3', '-u', '-c', source, str(target), str(speed)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=errors, text=True)
        rows = queue.Queue()

        def read():
            try:
                for line in process.stdout:
                    if line.startswith('{'):
                        rows.put(json.loads(line))
            except Exception as exc:
                rows.put({'error': str(exc), 'uncertain_motion': True})
            finally:
                rows.put(None)

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        result = None
        failure = None
        cancelled_at = None
        terminal_at = None
        # Native helper also has its own trajectory deadline.
        deadline = time.monotonic() + 1.875 * .78 / speed + 25
        try:
            while True:
                if terminal_at is not None and time.monotonic() - terminal_at > 2:
                    # The native action already confirmed its terminal state.
                    # A slow ROS/Python shutdown is cleanup, not lost motion.
                    if process.poll() is None:
                        process.kill()
                    break
                if terminal_at is None and (stop.is_set() or time.monotonic() > deadline) and cancelled_at is None:
                    cancelled_at = time.monotonic()
                    try:
                        process.stdin.write('\n'); process.stdin.flush()
                    except (BrokenPipeError, OSError):
                        pass
                if terminal_at is None and cancelled_at is not None and time.monotonic() - cancelled_at > 4:
                    raise LiftTrajectoryError('升降轨迹取消未得到确认', True)
                try:
                    row = rows.get(timeout=.05)
                except queue.Empty:
                    continue
                if row is None:
                    break
                if 'error' in row:
                    failure = row
                elif row.get('event') == 'finished':
                    result = row
                elif row.get('event') == 'progress':
                    update({k: v for k, v in row.items() if k != 'event'})
                if failure is not None or result is not None:
                    terminal_at = terminal_at or time.monotonic()
                    try:
                        process.stdin.close()
                    except (BrokenPipeError, OSError):
                        pass
            process.wait(timeout=2)
            if failure:
                raise LiftTrajectoryError(failure['error'], failure.get('uncertain_motion', False))
            if result is None:
                errors.seek(0)
                raise LiftTrajectoryError('升降轨迹进程异常：' + errors.read()[-500:], True)
            if result.get('cancelled') and not stop.is_set():
                raise LiftTrajectoryError('升降轨迹超时，已取消')
            return result
        except LiftTrajectoryError:
            raise
        except Exception as exc:
            raise LiftTrajectoryError('升降轨迹通信中断：' + str(exc), True) from exc
        finally:
            try:
                process.stdin.close()
            except (BrokenPipeError, OSError):
                pass
            if process.poll() is None:
                process.kill(); process.wait(timeout=2)
            reader.join(timeout=1)
            process.stdout.close()
