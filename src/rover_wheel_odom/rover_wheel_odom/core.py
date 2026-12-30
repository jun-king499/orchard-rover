import math

class Integrator:
    def __init__(self, radius=0.13, track=1.0, max_gap=0.5):
        if not all(math.isfinite(v) and v > 0 for v in (radius, track, max_gap)):
            raise ValueError('radius, track, max_gap must be finite and positive')
        self.radius, self.track, self.max_gap = radius, track, max_gap
        self.x = self.y = self.yaw = 0.0
        self.anchor = None

    def break_continuity(self):
        self.anchor = None

    def update(self, t, left, right):
        if not all(math.isfinite(v) for v in (t, left, right)) or t <= 0:
            self.break_continuity()
            raise ValueError('Invalid timestamp or wheel velocity')
        v = self.radius * (right + left) / 2.0
        w = self.radius * (right - left) / self.track
        state = 'initialized'
        if self.anchor is not None:
            old_t, old_v, old_w = self.anchor
            dt = t - old_t
            if dt <= 0:
                self.break_continuity()
                raise ValueError('Non-increasing timestamp')
            if dt > self.max_gap:
                state = 'gap'
            else:
                # Trapezoidal velocity estimate, exact constant-twist arc.
                av, aw = (v + old_v) / 2, (w + old_w) / 2
                angle = aw * dt
                distance = av * dt
                scale = 1.0 if abs(angle) < 1e-9 else math.sin(angle/2)/(angle/2)
                self.x += distance * scale * math.cos(self.yaw + angle/2)
                self.y += distance * scale * math.sin(self.yaw + angle/2)
                self.yaw = math.atan2(math.sin(self.yaw+angle), math.cos(self.yaw+angle))
                state = 'integrated'
        self.anchor = (t, v, w)
        return v, w, state
