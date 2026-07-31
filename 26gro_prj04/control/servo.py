import threading
import time
import random
from mvvm.control_indices import JointControlIdx


class ServoMotor:
    """
    Simulated servo motor — the Regelstrecke for the inner control loop.

    Two operating modes:
      Async/manual  — start() launches a background thread that drives
                      _current_angle toward _target_angle at max_speed.
                      Useful for slider-based manual control.
      Sync/control  — the InnerControlLoop calls step(u) directly, which
                      evaluates the discrete FIR plant model:
                          y[k] = u[k] + 0.5·u[k-1] + 0.25·u[k-2]
                      No background thread is started in this mode
                      (use_thread=False).
    """

    def __init__(
        self,
        idx: JointControlIdx,
        noise_enabled: bool = False,
        noise_amplitude: float = 0.01,
        use_thread: bool = True,
    ):
        self._idx = idx
        self._noise_enabled = noise_enabled
        self._noise_amplitude = noise_amplitude
        self._lock = threading.Lock()
        self._running = True

        self._current_angle: float = 0.0
        self._target_angle: float = 0.0

        # Control-signal history for the FIR plant model (step() interface)
        self._prev_stellgr: float = 0.0
        self._prev_prev_stellgr: float = 0.0

        self._max_speed: float = 0.4   # units/s  (async thread only)
        self._update_interval: float = 0.5  # s

        self._callbacks: list = []

        if use_thread:
            self._thread = threading.Thread(
                target=self._update_loop, daemon=True
            )
        else:
            self._thread = None

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------

    @property
    def noise_enabled(self) -> bool:
        return self._noise_enabled

    @noise_enabled.setter
    def noise_enabled(self, value: bool) -> None:
        self._noise_enabled = value

    @property
    def noise_amplitude(self) -> float:
        return self._noise_amplitude

    @noise_amplitude.setter
    def noise_amplitude(self, value: float) -> None:
        self._noise_amplitude = max(0.0, value)

    # ------------------------------------------------------------------
    # Synchronous plant interface — for the control loop (Aufgabe 4/5/7)
    # ------------------------------------------------------------------

    def step(self, stellgr: float) -> float:
        """
        Discrete-time FIR plant step (Regelstrecke):
            y[k] = u[k] + 0.5·u[k-1] + 0.25·u[k-2]

        Args:
            stellgr: Current control signal u[k] (PID output).

        Returns:
            New Istwert y[k].
        """
        with self._lock:
            position = (
                stellgr
                + 0.5 * self._prev_stellgr
                + 0.25 * self._prev_prev_stellgr
            )
            if self._noise_enabled and self._noise_amplitude > 0.0:
                position += random.gauss(0, self._noise_amplitude)  #rauschen gauss

            self._prev_prev_stellgr = self._prev_stellgr
            self._prev_stellgr = stellgr
            self._current_angle = position

        self._notify_callbacks(position)
        return position

    def reset(self, position: float = 0.0) -> None:
        """Reset plant state, position and control-signal history."""
        with self._lock:
            self._current_angle = position
            self._target_angle = position
            self._prev_stellgr = 0.0
            self._prev_prev_stellgr = 0.0

    # ------------------------------------------------------------------
    # Async interface — for manual / slider-based control
    # ------------------------------------------------------------------

    def set_angle(self, angle: float) -> None:
        with self._lock:
            self._target_angle = angle

    def inc_angle(self) -> None:
        with self._lock:
            self._target_angle += 0.05

    def dec_angle(self) -> None:
        with self._lock:
            self._target_angle -= 0.05

    def read_angle(self) -> float:
        """Return the most recently computed position."""
        with self._lock:
            return self._current_angle

    def register_read_positions_callback(self, callback) -> None:
        """Register a callable invoked after every position update."""
        self._callbacks.append(callback)

    def _notify_callbacks(self, value: float) -> None:
        for cb in self._callbacks:
            cb()

    def _update_loop(self) -> None:
        """Background thread: moves servo toward _target_angle at max_speed."""
        while self._running:
            with self._lock:
                delta = self._target_angle - self._current_angle
                step_size = self._max_speed * self._update_interval
                if abs(delta) <= step_size:
                    self._current_angle = self._target_angle
                else:
                    self._current_angle += step_size if delta > 0 else -step_size
                if self._noise_enabled:
                    self._current_angle += random.gauss(0, self._noise_amplitude)
            self._notify_callbacks(self._current_angle)
            time.sleep(self._update_interval)

    def start(self) -> None:
        """Start the background thread (async mode only)."""
        if self._thread is not None:
            self._thread.start()

    def stop(self) -> None:
        """Stop the background thread and wait for it to exit."""
        self._running = False
        if self._thread is not None:
            self._thread.join()
