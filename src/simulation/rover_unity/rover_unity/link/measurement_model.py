class MeasurementModel:
    """What the rover's sensors would report of a simulator state: coarse angles and noisy rates.

    Keeps the last wheel angles, for `drive_vel_mode` diff.

        model = MeasurementModel(config, ["fl_steer"], ["fl_drive"])
        pos, vel = model.measure(random.Random(1), t, {"fl_steer": 0.1}, {}, {"fl_drive": 2.0})
    """

    def __init__(self, cfg, steer_joints, drive_joints):
        self._cfg = cfg
        self._steer, self._drive = list(steer_joints), list(drive_joints)
        self._prev_drive = None  # (t, {joint: wheel angle}) for 'diff'

    def measure(self, rng, t, pos, vel, drive_pos):
        """(steer angles in rad, joint rates in rad/s) as measured at time t (s)."""
        m_pos, m_vel = {}, {}
        for j in self._steer:
            if j in pos:
                m_pos[j] = self._quant(pos[j])
            if j in vel:
                m_vel[j] = self._noisy(rng, vel[j])
        diff = self._cfg.drive_vel_mode == "diff" and drive_pos is not None
        for j in self._drive:
            if diff and self._has_previous(j, t, drive_pos):
                then, angles = self._prev_drive
                m_vel[j] = self._noisy(rng, (drive_pos[j] - angles[j]) / (t - then))
            elif j in vel:
                m_vel[j] = self._noisy(rng, vel[j])
        if diff:
            self._prev_drive = (t, dict(drive_pos))
        return m_pos, m_vel

    def _has_previous(self, joint, t, drive_pos):
        previous = self._prev_drive
        return (
            previous is not None and joint in drive_pos and joint in previous[1] and t > previous[0]
        )

    def _quant(self, x):
        q = self._cfg.steer_quant
        return round(x / q) * q if q > 0.0 else x

    def _noisy(self, rng, x):
        s = self._cfg.vel_noise
        return x + rng.gauss(0.0, s) if s > 0.0 else x
