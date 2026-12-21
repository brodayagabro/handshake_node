"""Stage 3 motion runner. The caller handles ROS, signals and the control mode."""
import fcntl
import gc
import time

from cyclonedds.qos import Policy, Qos
from unitree_sdk2py.core.channel import ChannelFactory, ChannelPublisher
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

from arm_sdk import DT, positions
from policy import Cycle, predict

ARM = 'rt/arm_sdk'
DEFAULT_TARGET = (0.446, -0.048, 0.089)


class Feedback:
    def __init__(self, sub):
        self.sub = sub
        self.conflict = False

    def other_writer(self, msg):
        self.conflict = True

    def check_owner(self):
        if self.conflict:
            raise RuntimeError('Другой контроллер отправляет команды в rt/arm_sdk')

    def read(self):
        # KeepLast(1) supplies the newest unread sample.
        msg = self.sub.Read(timeout=DT)
        if not isinstance(msg, LowState_):
            raise RuntimeError('Нет данных rt/lowstate на eth0')
        return positions(msg), msg


def cycle(state, model, writer, initial, stop_requested=lambda: False, on_phase=lambda p: None):
    motion = Cycle(model.env, initial)
    error = None
    last_phase = None
    while motion.phase != 'done':
        start = time.monotonic()
        state.check_owner()
        if stop_requested():
            motion.finish('canceled')
        if motion.phase != last_phase:
            last_phase = motion.phase
            on_phase(last_phase)
        q = msg = None
        if motion.phase != 'release':
            try:
                q, msg = state.read()
            except Exception as exc:
                # No valid feedback for a return. Fade the last sent pose.
                error = exc
                motion.transition('release')
        if motion.phase == 'approach':
            try:
                obs = model.observation(msg)
                cmd = motion.step(q, obs, lambda x: predict(model.net, x))
            except Exception as exc:
                # The return is independent of both MuJoCo and Torch.
                error = exc
                motion.finish('inference_error')
                cmd = motion.step()
        else:
            cmd = motion.step(q)
        state.check_owner()
        if not writer.Write(cmd, timeout=DT):
            raise RuntimeError('Ошибка записи в Arm SDK')
        time.sleep(max(0., DT - (time.monotonic() - start)))

    if error is not None:
        raise error
    on_phase('done')
    return motion.return_reason


def run_hardware(model, stop_requested, on_phase):
    """Keep the original Stage 3 ownership and feedback checks in both modes."""
    with open(__file__) as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        factory = ChannelFactory()
        qos = Qos(Policy.Reliability.Reliable(5_000_000), Policy.Lifespan(40_000_000))
        if not factory.Init(0, 'eth0', qos):
            raise RuntimeError('Ошибка инициализации DDS')
        sub = factory.CreateChannel('rt/lowstate', LowState_)
        monitor = factory.CreateChannel(ARM, LowCmd_)
        writer = None
        gc_enabled = gc.isenabled()
        try:
            sub.SetReader(Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(1)))
            state = Feedback(sub)
            monitor.SetReader(Qos(Policy.IgnoreLocal.Participant, Policy.Reliability.BestEffort),
                              state.other_writer)
            time.sleep(1.)
            state.check_owner()
            _, msg = state.read()
            for _ in range(8):
                predict(model.net, model.observation(msg))
            if stop_requested():
                return 'canceled'
            state.check_owner()
            writer = ChannelPublisher(ARM, LowCmd_)
            writer.Init()
            gc.collect()
            gc.disable()
            # Discard the sample queued during warm-up.
            sub.Read(timeout=DT)
            initial, _ = state.read()
            if stop_requested():
                return 'canceled'
            return cycle(state, model, writer, initial, stop_requested, on_phase)
        finally:
            if gc_enabled:
                gc.enable()
            if writer is not None:
                writer.Close()
            monitor.CloseReader()
            sub.CloseReader()
