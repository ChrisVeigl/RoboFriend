"""
Robofriend voice assistant.

Modules
  settings       technical settings (models, audio, camera, network)
  personality    character and mood (config/personality.yaml)
  memory         long-term memory: persons, places, objects, notes, photos
  skills         REST actions, e.g. smart home (config/skills.yaml)
  llm            the "brain": prompt, structured answers from Ollama
  assistant      one message in -> mood, actions, spoken reply out
  inputs         push-to-talk, voice detection, remote-only and text loops
  stt / tts      speech recognition (faster-whisper) / speech output (Piper)
  audio_effects  robot voice effect
  camera         webcam pictures on request
  remote_audio   WebSocket server for ESP32 push-to-talk devices and listeners
  cuda           CUDA DLL registration on Windows
"""
