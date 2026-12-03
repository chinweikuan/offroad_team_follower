"""Load the weights trained on macOS inside the container, compare outputs, time inference.

Run in the container with the PyTorch virtual environment, from the repository root:
    /opt/ml/bin/python tools/ml_smoke/infer_check.py --size small --threads 1

One control step runs the policy on one observation (batch 1), so latency is timed at
batch 1. --threads limits PyTorch's CPU threads so it does not compete with Gazebo.
"""

import argparse
import time
from pathlib import Path

import torch

from model import SmokePolicy

OUT = Path(__file__).parent / "out"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--size", choices=["small", "large"], default="small")
    parser.add_argument("--threads", type=int, default=1)
    parser.add_argument("--iterations", type=int, default=1000)
    args = parser.parse_args()

    torch.set_num_threads(args.threads)
    model = SmokePolicy(args.size)
    model.load_state_dict(torch.load(OUT / f"smoke_{args.size}.pt", weights_only=True))
    model.eval()

    check = torch.load(OUT / f"check_{args.size}.pt", weights_only=True)
    with torch.inference_mode():
        out = model(check["image"], check["vector"])
    diff_cpu = (out - check["out_cpu"]).abs().max().item()
    diff_mps = (out - check["out_mps"]).abs().max().item()
    print(f"torch {torch.__version__}, {args.size}, {args.threads} thread(s)")
    print(f"output difference vs host CPU: {diff_cpu:.2e}, vs host MPS: {diff_mps:.2e}")

    image, vector = check["image"][:1], check["vector"][:1]
    times = []
    with torch.inference_mode():
        for _ in range(50):  # warm-up
            model(image, vector)
        for _ in range(args.iterations):
            start = time.perf_counter()
            model(image, vector)
            times.append((time.perf_counter() - start) * 1000)
    times.sort()
    p50 = times[len(times) // 2]
    p99 = times[int(len(times) * 0.99) - 1]
    print(f"latency over {args.iterations} runs: p50 {p50:.2f} ms, p99 {p99:.2f} ms, "
          f"max {times[-1]:.2f} ms")


if __name__ == "__main__":
    main()
