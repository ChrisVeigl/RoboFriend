"""
Robot voice effects.

Two processing chains:

  classic (preset "subtle"):
      band-limit -> ring mod -> resonant combs -> bit crush -> saturation
      -> light hall -> limiter

  metal (presets "robot", "phaser", "dalek"):
      (pitch shift) -> band-limit -> metallic resonators -> flanger -> phaser
      -> (ring mod) -> saturation -> metallic reverb -> limiter

All times are given in milliseconds / Hz, so the effects sound the same
with every Piper voice, whatever its sample rate (16 kHz or 22.05 kHz).

Listen to all presets:   python -m robofriend.audio_effects "Hello, I am Robofriend."
"""

import numpy as np
from scipy import signal

ROBOT_PRESETS = {

    # gentle metallic coloration, voice stays natural
    "subtle": dict(
        style="classic",
        highpass_hz=120, lowpass_hz=7000,
        ring_freq_hz=70, ring_mix=0.0,
        metal_delays_ms=(2.5, 4.1), metal_feedback=0.80, metal_mix=0.50,
        downsample=1, bits=16, crush_mix=0.0,
        drive=1.2, reverb_mix=0.60,
    ),

    # clearly a robot: tin-can resonance, slow jet flanger, small metal room
    "robot": dict(
        style="metal",
        highpass_hz=160, lowpass_hz=7000,
        resonator_ms=(1.3, 2.1, 3.4, 5.5), resonator_feedback=0.82, resonator_mix=0.55,
        flanger_ms=(0.6, 3.5), flanger_rate_hz=0.35, flanger_mix=0.45,
        phaser_mix=0.0,
        ring_freq_hz=0, ring_mix=0.0,
        drive=1.5,
        reverb="tin", reverb_mix=0.35,
    ),

    # spacey android: sweeping phaser, light resonance, plate reverb
    "phaser": dict(
        style="metal",
        highpass_hz=140, lowpass_hz=7500,
        resonator_ms=(1.7, 2.9), resonator_feedback=0.75, resonator_mix=0.35,
        flanger_ms=(0.5, 2.0), flanger_rate_hz=0.2, flanger_mix=0.2,
        phaser_stages=10, phaser_hz=(250, 3500), phaser_rate_hz=0.45, phaser_mix=0.5,
        ring_freq_hz=0, ring_mix=0.0,
        drive=1.3,
        reverb="plate", reverb_mix=0.40,
    ),

    # heavy metal villain: lower voice, strong resonance, metallic shimmer,
    # only a touch of phaser and a small metal room
    "dalek": dict(
        style="metal",
        pitch_semitones=-4,
        highpass_hz=150, lowpass_hz=6000,
        resonator_ms=(1.1, 1.9, 2.7, 4.3, 6.1), resonator_feedback=0.88, resonator_mix=0.65,
        flanger_ms=(0.4, 2.5), flanger_rate_hz=0.3, flanger_mix=0.25,
        phaser_stages=6, phaser_hz=(300, 3000), phaser_rate_hz=0.3, phaser_mix=0.5,
        ring_freq_hz=420, ring_mix=0.38,      # high carrier: metallic shimmer, no chopping
        drive=2.0,
        reverb="tin", reverb_mix=0.35,
    ),
}

# Metallic reverbs: (comb delays ms, comb feedback, allpass delays ms, damping)
# Short, dense delays with high feedback ring like a metal room.
REVERBS = {
    "tin": ((7.3, 9.1, 11.7, 13.9), 0.78, (4.1, 1.7), 0.25),
    "plate": ((17.3, 19.7, 23.1, 27.9, 31.3), 0.82, (5.0, 1.7, 0.7), 0.35),
    "hall": ((29.7, 37.1, 41.1, 43.7, 53.3), 0.85, (5.0, 1.7), 0.4),
}


# ============================================================
# Building blocks
# ============================================================

def _samples(sample_rate, ms):
    return max(1, int(round(sample_rate * ms / 1000)))


def _comb_reverb(x, sample_rate, delay_ms, decay):
    """Feedback comb for reverb: y[n] = x[n - D] + decay * y[n - D]."""

    delay = int(sample_rate * delay_ms / 1000)

    if delay < 1:
        return np.zeros_like(x)

    b = np.zeros(delay + 1)
    b[delay] = 1.0
    a = np.zeros(delay + 1)
    a[0] = 1.0
    a[delay] = -decay

    return signal.lfilter(b, a, x).astype(np.float32)


def _resonator(x, sample_rate, delay_ms, feedback):
    """Resonant comb y[n] = x[n] + feedback * y[n - D] -> metallic ringing."""

    d = max(1, int(sample_rate * delay_ms / 1000))
    a = np.zeros(d + 1)
    a[0] = 1.0
    a[d] = -feedback

    return signal.lfilter([1.0], a, x).astype(np.float32)


def _damped_comb(x, sample_rate, delay_ms, feedback, damping):
    """Feedback comb with a one-pole low-pass in the loop (darker, smoother tail)."""

    d = _samples(sample_rate, delay_ms)
    # y[n] = x[n-d] + feedback * ((1-damping) y[n-d] + damping y[n-d-1])
    b = np.zeros(d + 1)
    b[d] = 1.0
    a = np.zeros(d + 2)
    a[0] = 1.0
    a[d] = -feedback * (1 - damping)
    a[d + 1] = -feedback * damping

    return signal.lfilter(b, a, x)


def _allpass(x, sample_rate, delay_ms, gain=0.6):
    """Schroeder all-pass: diffuses echoes into a dense reverb."""

    d = _samples(sample_rate, delay_ms)
    b = np.zeros(d + 1)
    b[0] = -gain
    b[d] = 1.0
    a = np.zeros(d + 1)
    a[0] = 1.0
    a[d] = -gain

    return signal.lfilter(b, a, x)


def _band_limit(x, sample_rate, low_hz, high_hz):

    high_hz = min(high_hz, 0.45 * sample_rate)
    sos = signal.butter(2, [low_hz, high_hz], btype="band", fs=sample_rate, output="sos")

    return signal.sosfilt(sos, x).astype(np.float32)


def _ring_modulate(x, sample_rate, freq_hz, mix):

    if mix <= 0:
        return x

    t = np.arange(len(x)) / sample_rate
    carrier = np.sin(2 * np.pi * freq_hz * t).astype(np.float32)

    return ((1 - mix) * x + mix * x * carrier).astype(np.float32)


def _bit_crush(x, downsample, bits, mix):

    if mix <= 0:
        return x

    crushed = np.repeat(x[::downsample], downsample)[:len(x)] if downsample > 1 else x
    levels = 2 ** (bits - 1)
    crushed = np.round(crushed * levels) / levels

    return ((1 - mix) * x + mix * crushed).astype(np.float32)


def _match_rms(x, reference):

    rms_x = np.sqrt(np.mean(x ** 2)) + 1e-9
    rms_ref = np.sqrt(np.mean(reference ** 2)) + 1e-9

    return (x * (rms_ref / rms_x)).astype(np.float32)


def _flanger(x, sample_rate, min_ms, max_ms, rate_hz):
    """
    Delay swept slowly between min_ms and max_ms, added to the dry signal:
    moving comb filter = "jet" / metallic sweep. Two voices with opposite
    sweep make it denser.
    """

    n = np.arange(len(x), dtype=np.float64)
    lfo = 0.5 * (1 + np.sin(2 * np.pi * rate_hz * n / sample_rate))

    lo, hi = min_ms * sample_rate / 1000, max_ms * sample_rate / 1000
    delayed1 = np.interp(n - (lo + (hi - lo) * lfo), n, x, left=0.0)
    delayed2 = np.interp(n - (lo + (hi - lo) * (1 - lfo)), n, x, left=0.0)

    return 0.5 * (delayed1 + delayed2)


def _phaser(x, sample_rate, stages, low_hz, high_hz, rate_hz, block=32):
    """
    Chain of first-order all-pass filters whose corner frequency sweeps
    between low_hz and high_hz (logarithmically). Mixed 50/50 with the dry
    signal this gives deep moving notches. Processed in short blocks with
    the filter state carried over; the sweep is so slow that the coefficient
    steps between blocks are inaudible.
    """

    out = np.zeros_like(x)
    states = [np.zeros(1) for _ in range(stages)]
    high_hz = min(high_hz, 0.45 * sample_rate)

    for start in range(0, len(x), block):

        t = start / sample_rate
        lfo = 0.5 * (1 + np.sin(2 * np.pi * rate_hz * t))
        freq = low_hz * (high_hz / low_hz) ** lfo
        w = np.tan(np.pi * freq / sample_rate)
        coeff = (w - 1) / (w + 1)

        y = x[start:start + block]
        for i in range(stages):
            y, states[i] = signal.lfilter([coeff, 1.0], [1.0, coeff], y, zi=states[i])

        out[start:start + block] = y

    return out


def _wsola(x, sample_rate, rate, frame_ms=40, tolerance_ms=10, overlap=4):
    """
    Change the duration without changing the pitch (rate > 1 = shorter).
    WSOLA: overlapping windowed frames are taken from the input at the new
    speed; each frame is shifted by up to tolerance_ms so that it continues
    the previous one as smoothly as possible (cross-correlation).
    """

    n = _samples(sample_rate, frame_ms) // overlap * overlap
    hop_out = n // overlap
    hop_in = hop_out * rate
    tol = _samples(sample_rate, tolerance_ms)
    window = np.hanning(n + 1)[:n]               # periodic Hann

    padded = np.concatenate([np.zeros(tol), x, np.zeros(n + tol + int(hop_in) + 1)])
    frames = int((len(x) / rate) / hop_out) + 1
    out = np.zeros(frames * hop_out + n)
    weight = np.zeros_like(out)                    # sum of windows, for normalization

    previous = tol                                 # input position of the last frame
    for k in range(frames):

        ideal = tol + int(round(k * hop_in))

        if k == 0:
            position = ideal
        else:
            # what would naturally follow the previous frame
            target = padded[previous + hop_out: previous + hop_out + n]
            start = max(0, ideal - tol)
            region = padded[start: ideal + tol + n]
            corr = np.correlate(region, target, mode="valid")
            position = start + int(np.argmax(corr))

        out[k * hop_out: k * hop_out + n] += window * padded[position: position + n]
        weight[k * hop_out: k * hop_out + n] += window
        previous = position

    out /= np.maximum(weight, 1e-3)
    return out[:int(round(len(x) / rate))]


def _pitch_shift(x, sample_rate, semitones):
    """
    Lower or raise the pitch, keeping the duration: resample (changes pitch
    and length), then WSOLA back to the original length. Formants move along,
    so a lower voice also sounds "bigger".
    """

    if not semitones:
        return x

    factor = 2 ** (semitones / 12)                 # < 1 = lower
    up, down = 100, int(round(100 * factor))
    stretched = signal.resample_poly(x, up, down)  # lower and longer by 1/factor

    return _wsola(stretched, sample_rate, len(stretched) / len(x))[:len(x)]


def _metal_reverb(x, sample_rate, kind):

    combs, feedback, allpasses, damping = REVERBS[kind]

    wet = sum(_damped_comb(x, sample_rate, d, feedback, damping) for d in combs) / len(combs)
    for d in allpasses:
        wet = _allpass(wet, sample_rate, d)

    return wet


# ============================================================
# Effect chains
# ============================================================

def _classic_effect(audio, sample_rate, p):

    x = _band_limit(audio, sample_rate, p["highpass_hz"], p["lowpass_hz"])
    x = _ring_modulate(x, sample_rate, p["ring_freq_hz"], p["ring_mix"])

    metal = sum(_resonator(x, sample_rate, d, p["metal_feedback"]) for d in p["metal_delays_ms"])
    metal = _match_rms(metal / len(p["metal_delays_ms"]), x)
    x = (1 - p["metal_mix"]) * x + p["metal_mix"] * metal

    x = _bit_crush(x, p["downsample"], p["bits"], p["crush_mix"])

    drive = p["drive"]
    x = np.tanh(drive * x) / np.tanh(drive)

    if p["reverb_mix"] > 0:
        reverb = (
            0.35 * _comb_reverb(x, sample_rate, 23, 0.35)
            + 0.30 * _comb_reverb(x, sample_rate, 31, 0.30)
            + 0.20 * _comb_reverb(x, sample_rate, 43, 0.25)
            + 0.15 * _comb_reverb(x, sample_rate, 57, 0.20)
        )
        x = (1 - p["reverb_mix"]) * x + p["reverb_mix"] * reverb

    return x


def _metal_effect(audio, sample_rate, p):

    audio = _pitch_shift(audio.astype(np.float64), sample_rate, p.get("pitch_semitones", 0))

    x = _band_limit(audio, sample_rate, p["highpass_hz"], p["lowpass_hz"]).astype(np.float64)
    dry_level = x

    # 1. metallic resonance: combs with uneven ("inharmonic") delays ring like sheet metal
    if p["resonator_mix"] > 0:
        res = sum(_resonator(x, sample_rate, d, p["resonator_feedback"]) for d in p["resonator_ms"])
        res = _match_rms(res, x).astype(np.float64)
        x = (1 - p["resonator_mix"]) * x + p["resonator_mix"] * res

    # 2. flanger: slowly moving comb, the "jet" sound
    if p["flanger_mix"] > 0:
        lo, hi = p["flanger_ms"]
        x = (1 - p["flanger_mix"]) * x + p["flanger_mix"] * _flanger(
            x, sample_rate, lo, hi, p["flanger_rate_hz"])

    # 3. phaser: sweeping notches
    if p.get("phaser_mix", 0) > 0:
        lo, hi = p["phaser_hz"]
        wet = _phaser(x, sample_rate, p["phaser_stages"], lo, hi, p["phaser_rate_hz"])
        x = (1 - p["phaser_mix"]) * x + p["phaser_mix"] * wet

    # 4. ring modulation with a HIGH carrier: metallic partials, no stutter
    if p.get("ring_mix", 0) > 0:
        x = _ring_modulate(x, sample_rate, p["ring_freq_hz"], p["ring_mix"])

    # 5. gentle saturation
    x = _match_rms(x, dry_level).astype(np.float64)
    drive = p["drive"]
    x = np.tanh(drive * x) / np.tanh(drive)

    # 6. metallic room
    if p["reverb_mix"] > 0:
        wet = _match_rms(_metal_reverb(x, sample_rate, p["reverb"]), x)
        x = (1 - p["reverb_mix"]) * x + p["reverb_mix"] * wet

    return x


def apply_robot_effect(audio, sample_rate, preset="subtle", tail_seconds=0.35):

    p = ROBOT_PRESETS[preset]

    audio = audio.astype(np.float32)

    # Normalize to a full-scale signal.
    peak = np.max(np.abs(audio)) if len(audio) else 0
    if peak > 0:
        audio = audio * (0.9 / peak)

    # Silent tail so resonances and reverb can ring out
    # (the metal reverbs need a bit longer).
    tail = tail_seconds if p["style"] == "classic" else max(tail_seconds, 0.6)
    audio = np.concatenate([audio, np.zeros(int(sample_rate * tail), dtype=np.float32)])

    if p["style"] == "classic":
        x = _classic_effect(audio, sample_rate, p)
    else:
        x = _metal_effect(audio, sample_rate, p)

    # Limiter
    peak = np.max(np.abs(x))
    if peak > 0.95:
        x = x * (0.95 / peak)

    return np.asarray(x, dtype=np.float32)


# ============================================================
# Listening test
# ============================================================

def _demo():
    """python -m robofriend.audio_effects ["text"] [--lang de] [--preset robot]"""

    import argparse
    import time

    import sounddevice as sd

    from . import settings as S
    from .tts import TextToSpeech

    parser = argparse.ArgumentParser(description="Listen to the robot voice presets")
    parser.add_argument("text", nargs="?", default=None)
    parser.add_argument("--lang", default=S.DEFAULT_LANGUAGE)
    parser.add_argument("--preset", default=None, help="only this preset")
    args = parser.parse_args()

    text = args.text or {"de": "Hallo, ich bin Robofriend. Was kann ich heute für dich tun?"}.get(
        args.lang, "Hello, I am Robofriend. What can I do for you today?")

    tts = TextToSpeech(S.PIPER_MODELS, S.DEFAULT_LANGUAGE)

    for name in [args.preset] if args.preset else ROBOT_PRESETS:
        tts.preset = name
        start = time.time()
        audio, sample_rate = tts.synthesize(text, args.lang)
        print(f"{name:8} ({time.time() - start:.2f}s to compute)")
        sd.play(audio.reshape(-1, 1), samplerate=sample_rate, blocking=True)
        time.sleep(0.4)


if __name__ == "__main__":
    _demo()
