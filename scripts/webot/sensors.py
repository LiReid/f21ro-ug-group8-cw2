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


def apply_noise(ground_raw, distances, noise_std, rng):
    """Add trial sensor noise to the physical quantities, not the network inputs.

    ``noise_std`` is a fraction of full scale (0.02 means 2 %):

    * ground sensors: ``raw += N(0, noise_std * GS_NOISE_SCALE)``.  This is
      equivalent to adding ``noise_std`` to the normalised blackness only
      while ``raw`` stays inside (330, 860); outside that range the
      normalisation clips.  White-floor readings (≈900, i.e. ≈40 counts,
      ≈3.8 sigma at std = 0.02) fall into that dead zone, so the old
      normalised-input noise carried a small positive bias (≈ +0.008
      blackness on white) that the raw-domain version does not have;
    * proximity: the raw -> distance lookup is strongly non-linear, so the
      noise is added *after* the lookup: ``d += N(0, noise_std * PS_MAX_RANGE)``
      clipped to ``[0, PS_MAX_RANGE]``.  Since ``closeness = 1 - d/PS_MAX_RANGE``
      is linear in ``d``, this matches adding ``noise_std`` to the normalised
      closeness.

    Draw order is fixed per control step -- gs0, gs1, gs2, then d0..d7 -- so a
    given seed produces the same perturbation for every controller that calls
    this helper.  ``noise_std == 0`` draws nothing, which keeps an unperturbed
    run (no supervisor, GUI demo) bit-identical to the old behaviour.
    """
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
