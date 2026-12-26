"""Fetch the three public clips at the version used in the paper."""
from pathlib import Path
import hashlib
import subprocess
from urllib.request import urlretrieve

ROOT = Path(__file__).resolve().parents[1]
VERSION = "3cd9c6ab0a5e0e68a110241804b8fd2e13e02af0"
URL = f"https://raw.githubusercontent.com/udacity/CarND-LaneLines-P1/{VERSION}/test_videos"


def main():
    folder = ROOT / "data"
    folder.mkdir(exist_ok=True)
    hashes = {name: digest for digest, name in
              (line.split() for line in (ROOT / "results/video-hashes.txt").read_text().splitlines())}
    for clip in ("solidWhiteRight", "solidYellowLeft", "challenge"):
        source = folder / f"{clip}.mp4"
        output = folder / f"{clip}.avi"
        if not source.exists():
            urlretrieve(f"{URL}/{source.name}", source)
        subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                        "-i", str(source), "-map", "0:v:0", "-an", "-c:v", "ffv1",
                        "-fps_mode", "passthrough", str(output)], check=True)
        digest = hashlib.sha256(output.read_bytes()).hexdigest()
        status = "matches paper input" if digest == hashes[output.name] else "different file hash"
        print(f"{output.name}: {status} ({digest})")


if __name__ == "__main__":
    main()
