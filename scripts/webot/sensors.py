from .constants import GS_NOISE_SCALE, PS_MAX_RANGE, PS_TABLE


def raw2distance(raw: float) -> float:
    if raw >= PS_TABLE[0][1]:
        return PS_TABLE[0][0]
    for (d0, v0), (d1, v1) in zip(PS_TABLE, PS_TABLE[1:]):
        if raw >= v1:
            t = (v0 - raw) / (v0 - v1)
            return d0 + t * (d1 - d0)
    return PS_MAX_RANGE


def closeness(distance: float) -> float:
    return max(0.0, min(1.0, 1.0 - distance / PS_MAX_RANGE))


# add Gaussian noise in physical units (raw gs, distance m) with fixed draw order
def apply_noise(ground_raw, distances, noise_std, rng):
    if noise_std <= 0.0:
        return list(ground_raw), list(distances)
    scale_gs = noise_std * GS_NOISE_SCALE
    scale_d = noise_std * PS_MAX_RANGE
    ground = [raw + rng.gauss(0.0, scale_gs) for raw in ground_raw]
    noisy_distances = []
    for distance in distances:
        value = distance + rng.gauss(0.0, scale_d)
        noisy_distances.append(max(0.0, min(PS_MAX_RANGE, value)))
    return ground, noisy_distances

# reviewed by Renjie Li in 26/12/10 20:23
