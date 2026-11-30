"""Optional local speech adapters for the learning workbench WebSocket."""

import argparse
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic

from websockets.exceptions import WebSocketException
from websockets.sync.client import connect

ASR = "/sim/speech/asr_result"
HEARD = "/sim/speech/heard"
TTS = "/sim/speech/tts_request"


def transcribe(audio: Path, model: Path, language: str) -> str:
    with TemporaryDirectory(prefix="puppypi-asr-") as directory:
        output = Path(directory) / "transcript"
        subprocess.run([
            "whisper-cli", "-m", str(model.resolve()), "-f", str(audio.resolve()),
            "-l", language, "-otxt", "-of", str(output), "-nt",
        ], check=True, timeout=120, stdout=subprocess.DEVNULL)
        transcript = output.with_suffix(".txt").read_text(encoding="utf-8").strip()
    if not 1 <= len(transcript) <= 240:
        raise ValueError("transcript must contain 1 to 240 characters; use a short recording")
    return transcript


def publish_transcript(socket, transcript):
    socket.send(json.dumps({"op": "subscribe", "topic": HEARD}))
    socket.send(json.dumps({"op": "publish", "topic": ASR, "msg": {"data": transcript}}))
    deadline = monotonic() + 4
    while monotonic() < deadline:
        packet = json.loads(socket.recv(timeout=deadline - monotonic()))
        if packet.get("topic") == HEARD and packet["msg"].get("data") == transcript:
            return
    raise TimeoutError("simulator did not acknowledge transcript")


def speak_requests(socket):
    socket.send(json.dumps({"op": "subscribe", "topic": TTS}))
    print("Listening for simulator speech requests. Press Ctrl+C to exit.", flush=True)
    for raw in socket:
        packet = json.loads(raw)
        if packet.get("topic") == TTS:
            line = packet["msg"].get("data")
            if isinstance(line, str) and 1 <= len(line) <= 240:
                subprocess.run(["say", "-f", "-"], input=line, text=True, check=True, timeout=35)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=os.getenv("PUPPYPI_BRIDGE_URL", "ws://127.0.0.1:5175/rosbridge"))
    commands = parser.add_subparsers(dest="command", required=True)
    asr = commands.add_parser("transcribe", help="run whisper-cli on a local audio file")
    asr.add_argument("audio", type=Path)
    asr.add_argument("--model", type=Path, required=True)
    asr.add_argument("--language", default="auto")
    commands.add_parser("speak", help="play new requests with the macOS say command")
    args = parser.parse_args()
    try:
        if args.command == "transcribe":
            result = transcribe(args.audio, args.model, args.language)
            with connect(args.url, open_timeout=5) as socket:
                publish_transcript(socket, result)
            print(result)
        else:
            with connect(args.url, open_timeout=5) as socket:
                speak_requests(socket)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, WebSocketException, subprocess.SubprocessError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
