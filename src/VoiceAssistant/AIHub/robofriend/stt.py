"""Speech recognition with faster-whisper, including language detection."""

import numpy as np


class SpeechRecognizer:

    def __init__(self, model, device, compute_type, beam_size, language,
                 min_language_confidence, default_language, supported_languages,
                 switch_confidence=0.85, switch_min_seconds=1.5, sample_rate=16000):

        # Imported here: on Windows the CUDA DLLs must be registered first.
        from faster_whisper import WhisperModel

        print("\nLoading faster-whisper...")

        self.model = WhisperModel(model, device=device, compute_type=compute_type,
                                  cpu_threads=4, num_workers=1)
        self.beam_size = beam_size
        self.language = language                   # None = detect, or a fixed code
        self.min_confidence = min_language_confidence
        self.switch_confidence = switch_confidence
        self.switch_min_seconds = switch_min_seconds
        self.sample_rate = sample_rate
        self.supported = set(supported_languages)
        self.current_language = default_language

        print("Whisper loaded.")

    def _choose_language(self, audio):
        """
        Decide the language of this utterance. Staying in the current
        language is easy, switching is hard: only between the supported
        languages, with high confidence and not for very short utterances.
        """

        if self.language:
            return self.language

        _, _, all_probs = self.model.detect_language(audio, vad_filter=True)

        probs = {lang: p for lang, p in all_probs if lang in self.supported}
        total = sum(probs.values())

        if not probs or total <= 0:
            print("[STT] No supported language detected, keeping", self.current_language)
            return self.current_language

        candidate = max(probs, key=probs.get)
        share = probs[candidate] / total           # e.g. P(de) / (P(de) + P(en))
        seconds = len(audio) / self.sample_rate
        current = self.current_language

        detail = ", ".join(f"{lang} {p:.2f}" for lang, p in sorted(probs.items(), key=lambda i: -i[1]))

        if candidate == current:
            print(f"[STT] Language {current} ({detail})")
            return current

        if probs[candidate] < self.min_confidence or share < self.switch_confidence:
            print(f"[STT] Language: maybe {candidate} ({detail}), not sure enough "
                  f"(switch at {self.switch_confidence:.2f}) - staying with {current}")
            return current

        if seconds < self.switch_min_seconds:
            print(f"[STT] Language: {candidate} ({detail}), but only {seconds:.1f}s - "
                  f"staying with {current}")
            return current

        print(f"[STT] Language switch {current} -> {candidate} ({detail})")
        self.current_language = candidate
        return candidate

    def transcribe(self, audio):
        """
        audio: float32 mono, 16 kHz. Returns (text, language) or None.
        The language is chosen first, then the speech is transcribed in it.
        """

        audio = np.asarray(audio, dtype=np.float32).reshape(-1)

        print(f"[AUDIO] {len(audio) / self.sample_rate:.2f}s")

        language = self._choose_language(audio)

        segments, _ = self.model.transcribe(
            audio,
            language=language,
            beam_size=self.beam_size,
            condition_on_previous_text=False,
            vad_filter=True,
            vad_parameters={"min_silence_duration_ms": 500},
        )

        # Transcription is lazy: consume the generator completely.
        text = " ".join(s.text.strip() for s in segments if s.text.strip()).strip()

        if not text:
            print("[STT] No speech recognized.")
            return None

        print(f"\n[STT: {language}] {text}")

        return text, language
