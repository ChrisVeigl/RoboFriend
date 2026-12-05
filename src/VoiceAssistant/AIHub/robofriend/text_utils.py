"""Small text helpers: whole-word phrase search in transcribed speech."""

import re


def normalize_text(text):
    """Lowercase, drop punctuation, pad with spaces for whole-word search."""

    text = text.lower().replace("’", "'")
    text = re.sub(r"[^\w\s']", " ", text)

    return " " + " ".join(text.split()) + " "


def matches_pattern(text, patterns):
    """True if one of the regular expressions matches the normalized text."""
    normalized = normalize_text(text)
    return any(re.search(pattern, normalized) for pattern in patterns)


def contains_phrase(text, phrases):
    normalized = normalize_text(text)
    return any(f" {normalize_text(phrase).strip()} " in normalized for phrase in phrases)
