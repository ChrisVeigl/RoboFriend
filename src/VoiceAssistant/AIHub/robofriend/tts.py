"""Text-to-speech with Piper (one voice per language) plus the robot effect."""

import io
import os
import wave

import numpy as np

try:
    from piper_tts import PiperVoice          # piper-tts >= 1.4
except ImportError:                           # older versions
    from piper import PiperVoice

from .audio_effects import apply_robot_effect


class TextToSpeech:

    def __init__(self, models, default_language, preset="subtle", tail_seconds=0.35):

        self.default_language = default_language
        self.preset = preset
        self.tail_seconds = tail_seconds
        self.voices = {}

        print("\nLoading Piper TTS voices...")

        for lang, path in models.items():

            if not os.path.isfile(path):
                print(f"[TTS] WARNING: voice file for '{lang}' not found: {path}")
                continue

            self.voices[lang] = PiperVoice.load(path)
            print(f"[TTS] Voice loaded: {lang} -> {os.path.basename(path)}")

        if default_language not in self.voices:
            raise RuntimeError(f"Default voice '{default_language}' could not be loaded.")

    def synthesize(self, text, lang):
        """Returns (float32 mono audio with robot effect, sample_rate)."""

        voice = self.voices.get(lang) or self.voices[self.default_language]

        buffer = io.BytesIO()

        with wave.open(buffer, "wb") as wav_file:
            voice.synthesize_wav(text, wav_file)

        buffer.seek(0)

        with wave.open(buffer, "rb") as wav_file:
            sample_rate = wav_file.getframerate()
            channels = wav_file.getnchannels()
            sample_width = wav_file.getsampwidth()
            data = wav_file.readframes(wav_file.getnframes())

        if sample_width != 2:
            raise RuntimeError(f"Unexpected Piper sample width: {sample_width}")

        audio = np.frombuffer(data, dtype=np.int16).astype(np.float32) / 32768.0

        if channels > 1:
            audio = audio.reshape(-1, channels).mean(axis=1)

        audio = apply_robot_effect(audio, sample_rate, self.preset, self.tail_seconds)

        return audio, sample_rate
