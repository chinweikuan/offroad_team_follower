"""Train the stand-in policy on synthetic data on macOS, on MPS and on the CPU.

Run in the offroad_ml conda environment (environment.yml), from the repository root:
    python tools/ml_smoke/train_mac.py --size small

The targets are a fixed function of the inputs, so the loss can actually fall. This
checks that training runs on the Apple GPU; it says nothing about learning the task.

Writes to tools/ml_smoke/out/ (not committed):
    smoke_<size>.pt  the weights trained on MPS
    check_<size>.pt  fixed test inputs and this host's outputs for them, which
                     infer_check.py compares against inside the container
"""

import argparse
import time
from pathlib import Path

import torch
from torch import nn

from model import ACTION_SIZE, IMAGE_SHAPE, VECTOR_SIZE, SmokePolicy, parameter_count

OUT = Path(__file__).parent / "out"


def make_data(n: int, generator: torch.Generator):
    image = torch.rand((n, *IMAGE_SHAPE), generator=generator)
    vector = torch.randn((n, VECTOR_SIZE), generator=generator)
    # Learnable target: mixes image brightness per channel and the vector.
    mix = torch.randn((VECTOR_SIZE + IMAGE_SHAPE[0], ACTION_SIZE), generator=generator)
    features = torch.cat([vector, image.mean(dim=(2, 3))], dim=1)
    target = torch.tanh(features @ mix)
    return image, vector, target


def train(size: str, device: str, data, epochs: int, batch: int, seed: int):
    torch.manual_seed(seed)
    model = SmokePolicy(size).to(device)
    optim = torch.optim.Adam(model.parameters(), lr=1e-3)
    image, vector, target = (t.to(device) for t in data)
    losses, epoch_seconds = [], []
    for _ in range(epochs):
        start = time.perf_counter()
        total = 0.0
        for i in range(0, len(image), batch):
            loss = nn.functional.mse_loss(model(image[i:i + batch], vector[i:i + batch]),
                                          target[i:i + batch])
            optim.zero_grad()
            loss.backward()
            optim.step()
            total += loss.item() * len(image[i:i + batch])
        if device == "mps":
            torch.mps.synchronize()
        epoch_seconds.append(time.perf_counter() - start)
        losses.append(total / len(image))
    return model, losses, epoch_seconds


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--size", choices=["small", "large"], default="small")
    parser.add_argument("--samples", type=int, default=4096)
    parser.add_argument("--epochs", type=int, default=5)
    parser.add_argument("--batch", type=int, default=64)
    args = parser.parse_args()

    assert torch.backends.mps.is_available(), "MPS is not available"
    print(f"torch {torch.__version__}, model {args.size}: "
          f"{parameter_count(SmokePolicy(args.size)):,} parameters")

    data = make_data(args.samples, torch.Generator().manual_seed(0))
    results = {}
    for device in ("mps", "cpu"):
        model, losses, seconds = train(args.size, device, data, args.epochs, args.batch, seed=1)
        results[device] = model
        print(f"{device}: loss {losses[0]:.4f} -> {losses[-1]:.4f}, "
              f"{sum(seconds[1:]) / (len(seconds) - 1):.2f} s per epoch (after the first)")

    # Save the MPS-trained weights, then record this host's outputs for fixed inputs.
    OUT.mkdir(exist_ok=True)
    model = results["mps"].to("cpu").eval()
    torch.save(model.state_dict(), OUT / f"smoke_{args.size}.pt")
    gen = torch.Generator().manual_seed(42)
    image = torch.rand((8, *IMAGE_SHAPE), generator=gen)
    vector = torch.randn((8, VECTOR_SIZE), generator=gen)
    with torch.inference_mode():
        out_cpu = model(image, vector)
        out_mps = model.to("mps")(image.to("mps"), vector.to("mps")).cpu()
    print(f"host CPU vs MPS output difference: {(out_cpu - out_mps).abs().max().item():.2e}")
    torch.save({"image": image, "vector": vector, "out_cpu": out_cpu, "out_mps": out_mps},
               OUT / f"check_{args.size}.pt")
    print(f"saved {OUT / f'smoke_{args.size}.pt'} and {OUT / f'check_{args.size}.pt'}")


if __name__ == "__main__":
    main()
