"""Container-only overlay. Acquire a new stopped frame before selecting the next segment."""
from pathlib import Path
p=Path('/jazzy_ws/src/atom_xarm_sim/atom_xarm_sim/tasks/executive.py')
src=p.read_text()
old="            tag_second = self._fresh_observation(updates, 'alignment')"
assert src.count(old)==1
src=src.replace(old,'''            import time as _clock
            import rclpy as _ros
            begin = _clock.monotonic()
            prev = self.approach_phase
            self.approach_phase = 'stationary_refresh'
            before = len(self.all_observations)
            try:
                while _ros.ok() and _clock.monotonic()-begin < 8.0:
                    _ros.spin_once(self, timeout_sec=0.05)
                    if self.rack_observation_wall > begin and len(self.all_observations)>before:
                        new=self.all_observations[-1]
                        if new['pose']['stamp_sec'] > updates[-1]['pose']['stamp_sec']:
                            updates=[new]
                            break
                else:
                    raise RuntimeError('timed out waiting for a new stationary observation')
            finally:
                self.approach_phase=prev
'''+old)
p.write_text(src)
