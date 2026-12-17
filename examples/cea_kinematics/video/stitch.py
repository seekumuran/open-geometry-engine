"""Stitch the CEA Kinematics clips into one video.

    python stitch.py --raw <dir with rover.mp4 drone.mp4 field.mp4> --out <final.mp4>

Order: rover -> drone -> field. Each clip keeps every frame (no re-timing); between clips there is a
short dip to black (0.25 s fade out + 0.25 s fade in). No text, captions, cards or overlays are added:
the only filters are fade, concat and the encoder. A silent stereo AAC track is muxed so players and
upload sites treat the file as a normal video.
"""
import argparse
import json
import pathlib
import subprocess
import sys

CLIPS = ["rover", "drone", "field"]
FADE = 0.25  # seconds


def duration(path: pathlib.Path) -> float:
    out = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "json", str(path)],
                         check=True, capture_output=True, text=True).stdout
    return float(json.loads(out)["format"]["duration"])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    raw = pathlib.Path(args.raw)
    files = [raw / f"{c}.mp4" for c in CLIPS]
    missing = [str(f) for f in files if not f.exists()]
    if missing:
        print("missing clips:", ", ".join(missing), file=sys.stderr)
        return 1

    inputs, chains = [], []
    for i, f in enumerate(files):
        inputs += ["-i", str(f)]
        d = duration(f)
        fx = []
        if i > 0:
            fx.append(f"fade=t=in:st=0:d={FADE}")
        if i < len(files) - 1:
            fx.append(f"fade=t=out:st={d - FADE:.4f}:d={FADE}")
        chain = ",".join(["setpts=PTS-STARTPTS", "fps=60", "format=yuv420p"] + fx)
        chains.append(f"[{i}:v]{chain}[v{i}]")
    graph = ";".join(chains) + ";" + "".join(f"[v{i}]" for i in range(len(files))) + f"concat=n={len(files)}:v=1:a=0[v]"
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cmd = ["ffmpeg", "-y", "-loglevel", "error", *inputs,
           "-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=48000",
           "-filter_complex", graph, "-map", "[v]", "-map", f"{len(files)}:a",
           "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p", "-r", "60",
           "-c:a", "aac", "-b:a", "128k", "-shortest", "-movflags", "+faststart", str(out)]
    subprocess.run(cmd, check=True)
    print(f"stitch: {out} ({duration(out):.1f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
