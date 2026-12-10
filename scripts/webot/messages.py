import json
# msg portocol

# parse "config <noise_std> <seed>" or {"type": "config", "noise": ..., "seed": ...}
# returns (noise_std, seed) or None for unrelated / malformed messages
def parse_config(message):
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
        if "noise" in payload:
            raw_std = payload["noise"]
        elif "noise_std" in payload:
            raw_std = payload["noise_std"]
        else:
            return None
        # require explicit int seed (reject bool)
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

# reviewed by Renjie Li in 26/12/10 20:20
