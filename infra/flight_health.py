"""Pinned PX4 v1.17 GNSS-assisted Phase1 test preflight flag contract."""


def estimator_health_error(flags):
    # v1.17 legacy CONST_POS(128) also includes vehicle_at_rest. It is not
    # independently a fault when GNSS position aiding(512) is active.
    if flags & 63 != 63:
        return 'PX4 attitude/local velocity/local position/vertical estimate not valid'
    if not flags & 256:
        return 'PX4 horizontal aiding is not active'
    if not flags & 512:
        return 'Phase1 GNSS development baseline lacks active external position aiding (fake-only/constant mode not accepted)'
    if flags & 1024:
        return 'PX4 GNSS innovation glitch detected'
    if flags & 2048:
        return 'PX4 accelerometer inconsistency detected'
    return None
