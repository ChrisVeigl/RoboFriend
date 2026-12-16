"""
Robofriend voice assistant - start script.

    python voice_assistant.py                 push-to-talk (hold SPACE)
    python voice_assistant.py --vad           automatic voice detection
    python voice_assistant.py --remote        + ESP32 push-to-talk devices
    python voice_assistant.py --remote-only   only remote devices
    python voice_assistant.py --no-robot      do not accept the PathFollower robot
    python voice_assistant.py --pi-host IP    the robot's Raspberry Pi (face, ears, sounds, live camera)
    python voice_assistant.py --text          type instead of speaking
    python voice_assistant.py --no-gui        console only, no window

The program lives in the robofriend package, the robot's character in
config/personality.yaml, its skills in config/skills.yaml.
"""

import argparse
import sys

from robofriend import settings as S


def parse_args():

    p = argparse.ArgumentParser(description="Robofriend voice assistant")

    p.add_argument("--mic", type=int, default=None, help="microphone device index")
    p.add_argument("--list-mics", action="store_true", help="list microphones and exit")
    p.add_argument("--vad", action="store_true",
                   help="automatic voice activity detection instead of push-to-talk")

    p.add_argument("--text", action="store_true",
                   help="type messages instead of speaking (no microphone, no Whisper)")
    p.add_argument("--lang", default=S.DEFAULT_LANGUAGE, choices=sorted(S.PIPER_MODELS),
                   help="reply language in --text mode")
    p.add_argument("--mute", action="store_true",
                   help="no speech output on this computer (remote devices still get audio)")

    p.add_argument("--cam", type=int, default=None, help="webcam index")
    p.add_argument("--list-cams", action="store_true", help="list webcams and exit")
    p.add_argument("--no-camera", action="store_true", help="disable the camera")

    p.add_argument("--no-skills", action="store_true", help="disable skills (smart home etc.)")
    p.add_argument("--smart-home", default=S.SMART_HOME, choices=["openhab", "sim"],
                   help=f"which smart home the skills operate: the real one (openHAB) or "
                        f"the simulator in smart_home_sim (default {S.SMART_HOME})")
    p.add_argument("--no-gui", action="store_true",
                   help="console only: no window with settings, conversation and memory")

    p.add_argument("--remote", action="store_true",
                   help="accept remote devices (ESP32-S3-BOX, ESP-VoCat, listeners)")
    p.add_argument("--remote-port", type=int, default=S.REMOTE_PORT,
                   help="WebSocket port for remote devices")
    p.add_argument("--remote-only", action="store_true",
                   help="no local microphone, only remote devices (implies --remote)")
    p.add_argument("--no-robot", action="store_true",
                   help="do not accept the PathFollower robot (it uses the remote port)")
    p.add_argument("--pi-host", default=None,
                   help=f"address of the robot's Raspberry Pi (default {S.ROBOT_PI_HOST})")
    p.add_argument("--no-robot-pi", action="store_true",
                   help="do not use the robot's Raspberry Pi (face, ears, sounds, live camera)")

    return p.parse_args()


def check_ollama():

    import ollama

    print("\nChecking Ollama...")

    try:
        models = [m.model for m in ollama.list().models]
    except Exception as error:  # noqa: BLE001
        print("Cannot connect to Ollama:", error)
        print("Make sure Ollama is running.")
        sys.exit(1)

    if not any(m == S.OLLAMA_MODEL or m.split(":")[0] == S.OLLAMA_MODEL for m in models):
        print(f"Model '{S.OLLAMA_MODEL}' is not installed. Run:  ollama pull {S.OLLAMA_MODEL}")
        sys.exit(1)

    print("Ollama OK, model:", S.OLLAMA_MODEL)


def main():

    args = parse_args()

    if args.list_mics:
        import sounddevice as sd
        print(sd.query_devices())
        return

    if args.list_cams:
        from robofriend.camera import list_cameras
        list_cameras()
        return

    remote_only = args.remote_only
    remote_enabled = S.REMOTE_ENABLED or args.remote or remote_only
    robot_enabled = S.ROBOT_ENABLED and not args.no_robot

    # ---- speech recognition (not needed for typed input) ----
    stt = None

    if not args.text or remote_enabled:

        if S.WHISPER_DEVICE == "cuda" and sys.platform == "win32":
            from robofriend.cuda import register_cuda_dlls
            register_cuda_dlls()

        from robofriend.stt import SpeechRecognizer

        stt = SpeechRecognizer(S.WHISPER_MODEL, S.WHISPER_DEVICE, S.WHISPER_COMPUTE_TYPE,
                               S.WHISPER_BEAM_SIZE, S.LANGUAGE, S.MIN_LANGUAGE_CONFIDENCE,
                               S.DEFAULT_LANGUAGE, S.PIPER_MODELS,
                               switch_confidence=S.LANGUAGE_SWITCH_CONFIDENCE,
                               switch_min_seconds=S.LANGUAGE_SWITCH_MIN_SECONDS,
                               sample_rate=S.SAMPLE_RATE)

    # ---- speech output ----
    from robofriend.tts import TextToSpeech

    tts = TextToSpeech(S.PIPER_MODELS, S.DEFAULT_LANGUAGE, S.ROBOT_PRESET, S.REVERB_TAIL_SECONDS)

    if stt is not None:
        stt.supported = set(tts.voices)      # only answer in languages with a voice

    check_ollama()

    # ---- character, memory, skills ----
    from robofriend.memory import MemoryStore
    from robofriend.personality import Personality
    from robofriend.skills import SkillManager

    personality = Personality(S.PERSONALITY_FILE)
    memory = MemoryStore(S.MEMORY_DIR)
    S.SMART_HOME = args.smart_home                 # also used when the window reloads skills.yaml
    skills = None if args.no_skills else SkillManager(S.SKILLS_FILE, S.SMART_HOME)

    # ---- the robot's Raspberry Pi (face, ears, sounds, live camera) ----
    pi = None

    if S.ROBOT_PI_ENABLED and not args.no_robot_pi:

        from robofriend.robot_pi import RobotPi

        pi = RobotPi(args.pi_host or S.ROBOT_PI_HOST, S.ROBOT_PI_API_PORT, S.ROBOT_PI_STREAM_PORT)
        pi.mood = personality.mood
        pi.start()

    # ---- camera ----
    camera = None

    if S.CAMERA_ENABLED and not args.no_camera:

        from robofriend.camera import Camera

        camera = Camera(args.cam if args.cam is not None else S.CAMERA_INDEX,
                        S.CAMERA_WARMUP_FRAMES, S.CAMERA_MAX_SIZE, S.CAMERA_JPEG_QUALITY,
                        S.CAMERA_SAVE_SNAPSHOT)

        print("\nChecking webcam...")

        if not camera.available:
            print("[CAMERA] OpenCV is not installed (pip install opencv-python). Camera disabled.")
            camera = None
        elif camera.capture() is None:
            print("[CAMERA] WARNING: test picture failed. Try --list-cams and --cam N.")
        else:
            print("[CAMERA] Webcam OK.")

    if pi is not None and S.ROBOT_PI_CAMERA and S.CAMERA_ENABLED and not args.no_camera:
        from robofriend.camera import RobotCamera
        camera = RobotCamera(pi, camera, S.CAMERA_SAVE_SNAPSHOT)

    # ---- remote devices and the robot (one WebSocket server) ----
    remote = None
    robot = None

    if remote_enabled or robot_enabled:

        from robofriend.remote_audio import RemoteAudioServer, local_ip_addresses

        print("\nStarting the server for " + " and ".join(
            (["remote audio devices"] if remote_enabled else []) + (["the robot"] if robot_enabled else []))
            + "...")

        remote = RemoteAudioServer(
            host=S.REMOTE_HOST, port=args.remote_port, sample_rate=S.REMOTE_SAMPLE_RATE,
            token=S.REMOTE_TOKEN, max_recording_seconds=S.MAX_RECORDING_SECONDS,
            min_recording_seconds=S.MIN_SPEECH_DURATION, lead_seconds=S.REMOTE_AUDIO_LEAD_SECONDS,
            accept_audio=remote_enabled)

        if robot_enabled:
            from robofriend.robot_link import RobotLink
            from robofriend.robot_log import RobotLog
            robot = RobotLink(remote, log=RobotLog(S.ROBOT_LOG_DIR), settings_file=S.ROBOT_SETTINGS_FILE)

        try:
            remote.start()
        except Exception as error:  # noqa: BLE001
            print("[REMOTE] Cannot start the server:", error)
            sys.exit(1)

        for ip in local_ip_addresses() or ["<this computer's IP>"]:
            print(f"[REMOTE] Listening on ws://{ip}:{args.remote_port}")

        # camera and map pictures for the screens of the push-to-talk boxes
        if remote_enabled and S.BOX_VIEW_ENABLED:
            from robofriend.box_view import DeviceViews
            DeviceViews(remote, pi=pi, link=robot, floorplan_dir=S.ROBOT_FLOORPLAN_DIR,
                        camera_fps=S.BOX_VIEW_CAMERA_FPS, camera_quality=S.BOX_VIEW_CAMERA_QUALITY,
                        map_fps=S.BOX_VIEW_MAP_FPS, map_quality=S.BOX_VIEW_MAP_QUALITY,
                        map_span_m=S.BOX_VIEW_MAP_SPAN_M).start()

    # ---- assemble ----
    from robofriend import inputs
    from robofriend.assistant import Assistant
    from robofriend.llm import Brain

    brain = Brain(personality, memory, skills, S.OLLAMA_MODEL, S.OLLAMA_NUM_CTX,
                  S.OLLAMA_TEMPERATURE, S.OLLAMA_MAX_TOKENS, S.OLLAMA_KEEP_ALIVE,
                  S.HISTORY_MAX_MESSAGES, S.MEMORY_CONTEXT_MAX_CHARS, S.LANGUAGE_NAMES)

    robot_skill = None
    if robot is not None and S.ROBOT_SKILL_ENABLED:
        from robofriend.robot_skill import RobotSkill
        robot_skill = RobotSkill(robot, S.ROBOT_FLOORPLAN_DIR, S.ROBOT_SKILL_MOODS)

    assistant = Assistant(brain, personality, memory, skills, tts, stt, camera, remote,
                          mute=args.mute, robot=robot, robot_skill=robot_skill, pi=pi)

    if S.OLLAMA_WARMUP_MAX_SECONDS > 0:
        try:
            brain.warm_up(S.OLLAMA_WARMUP_MAX_SECONDS, with_image=camera is not None)
        except KeyboardInterrupt:
            print("\nStopped.")
            return

    use_gui = S.GUI_ENABLED and not args.no_gui
    vad = args.vad or not S.PUSH_TO_TALK

    if args.text:
        mode = "typed text"
    elif remote_only:
        mode = "remote devices only"
    elif vad:
        mode = "automatic voice detection"
    else:
        mode = "push-to-talk (button / SPACE in the window)" if use_gui else "push-to-talk (SPACE)"

    print("\n===================================")
    print(f" {personality.name.upper()} VOICE ASSISTANT")
    print("===================================")
    print("Model:   ", S.OLLAMA_MODEL)
    print("Input:   ", mode)
    print("Voices:  ", ", ".join(tts.voices), "(muted)" if args.mute else "")
    print("Mood:    ", personality.mood)
    print("Memory:  ", f"{len(memory.entries)} entries in {S.MEMORY_DIR}")
    print("Skills:  ", ", ".join(skills.devices) if skills else "disabled")
    print("Camera:  ", (camera.describe() if hasattr(camera, "describe") else f"webcam {camera.index}")
          + " (on request)" if camera else "disabled")
    print("Robot Pi:", f"http://{pi.host}:{S.ROBOT_PI_API_PORT} (face, ears, sounds, live view)"
          if pi else "disabled")
    print("Remote:  ", f"port {args.remote_port}, local playback: {S.REMOTE_LOCAL_PLAYBACK}"
          if remote_enabled else "disabled")
    print("Robot:   ", (f"waiting for the PathFollower on port {args.remote_port}"
                        + (", driving by voice: " + (", ".join(robot_skill.locations()) or "no map exported yet")
                           if robot_skill else ", driving by voice off"))
          if robot else "disabled")
    print("Press CTRL+C to exit.\n")

    if use_gui:
        run_with_gui(assistant, inputs, args, mode, vad, remote_only)
        return

    try:
        if args.text:
            inputs.run_text(assistant, args.lang)
        elif remote_only:
            inputs.run_remote_only(assistant)
        else:
            mic = inputs.Microphone(args.mic)
            if vad:
                inputs.run_vad(assistant, mic)
            else:
                inputs.run_push_to_talk(assistant, mic)

    except KeyboardInterrupt:
        print("\n\nStopping...")

    finally:
        try:
            assistant.shutdown()          # summarize the open conversation into memory
        except KeyboardInterrupt:
            pass
        print("Voice assistant stopped.")


def run_with_gui(assistant, inputs, args, mode, vad, remote_only):

    from robofriend.gui import AssistantGui

    mic_name = "-"
    ptt_key = None

    if not (args.text or remote_only):
        import sounddevice as sd
        try:
            device = sd.query_devices(args.mic if args.mic is not None else sd.default.device[0])
            mic_name = f"{device['name']} (#{device['index']})"
        except Exception:  # noqa: BLE001
            mic_name = "default" if args.mic is None else f"#{args.mic}"
        if not vad:
            ptt_key = inputs.GuiPttKey()

    gui = AssistantGui(assistant, {
        "mode": mode, "mic": mic_name, "text_lang": args.lang,
        "remote_port": args.remote_port, "vad": vad and not (args.text or remote_only),
    }, ptt_key)

    if args.text or remote_only:
        def worker():
            inputs.run_idle(assistant)
    elif vad:
        def worker():
            inputs.run_vad(assistant, inputs.Microphone(args.mic))
    else:
        def worker():
            inputs.run_push_to_talk(assistant, inputs.Microphone(args.mic), key=ptt_key)

    try:
        gui.run(worker)
    finally:
        print("Saving the conversation to memory...")
        try:
            assistant.shutdown()
        except KeyboardInterrupt:
            pass
        print("Voice assistant stopped.")


if __name__ == "__main__":
    main()
