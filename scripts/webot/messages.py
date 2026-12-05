"""Message parsing shared by the e-puck controllers.

Only the perturbation message is common to all three controllers; the rest of
each protocol (ER: ``genes``/``start``/``stop`` text, NR: JSON commands) stays
controller specific.
"""

import json


def parse_config(message):
    """Return ``(noise_std, seed)`` when ``message`` is a config, else ``None``.

    Accepted forms::

        config <noise_std> <seed>
        {"type": "config", "noise": 0.02, "seed": 5}

    The JSON form also accepts ``command`` instead of ``type`` and
    ``noise_std`` instead of ``noise``.  Both ``noise`` and ``seed`` are
    required in the JSON form -- they are never defaulted, so a message that
    forgets the seed cannot silently give all three controllers the same noise
    sequence.  Anything else -- unknown text, a different JSON command,
    malformed JSON, a missing field -- returns ``None``; this function never
    raises, so the caller can forward unknown messages to the
    controller-specific protocol.
    """
    if not isinstance(message, str):
        return None
    text = message.strip()
    if not text:
        return None
    if text[0] == "{":
        try:
            payload = json.loads(text)
        except ValueError:
            return None
        if not isinstance(payload, dict):
            return None
        if payload.get("type", payload.get("command")) != "config":
            return None
        # Both fields are required: a silent default seed would make all three
        # controllers share the same noise sequence without anyone noticing.
        if "noise" in payload:
            raw_std = payload["noise"]
        elif "noise_std" in payload:
            raw_std = payload["noise_std"]
        else:
            return None
        if "seed" not in payload or isinstance(payload["seed"], bool):
            return None
        try:
            std = float(raw_std)
            seed = int(payload["seed"])
        except (TypeError, ValueError):
            return None
        return std, seed
    parts = text.split()
    if len(parts) >= 3 and parts[0] == "config":
        try:
            return float(parts[1]), int(parts[2])
        except ValueError:
            return None
    return None
