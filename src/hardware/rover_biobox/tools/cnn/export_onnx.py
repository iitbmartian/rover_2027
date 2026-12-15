"""Write the ONNX file of one tube's concentration CNN, for the rover's assay_model (needs PyTorch).

    python export_onnx.py --tube t2_dpa --weights t2_dpa.pt --out models/
    python export_onnx.py --tube random_cnn --random --out <fixtures>   # test fixtures only

A weights file is a torch.save of {"state_dict": ..., "mean": [r, g, b], "std": [r, g, b]}, the
statistics of the 0..1 RGB training crops. --random weights are never used on the rover.
"""

import argparse
from pathlib import Path

import torch
from concentration_cnn import ConcentrationCnn, Normalised

OPSET = 13
SIZE = 64  # pixels, as CnnInput of rover_biobox


class CnnExporter:
    """Exports a network as <tube>.onnx: input "crop" 1 x 3 x 64 x 64, output "concentration".

    Example:
        CnnExporter(Normalised(network, mean, std)).write(Path("models"), "t2_dpa")
    """

    def __init__(self, network):
        self._network = network.eval()

    @classmethod
    def from_weights(cls, path):
        """The normalised network of a weights file."""
        saved = torch.load(path, map_location="cpu")
        network = ConcentrationCnn()
        network.load_state_dict(saved["state_dict"])
        return cls(Normalised(network, saved["mean"], saved["std"]))

    @classmethod
    def random(cls, seed=0):
        """Random weights and plain statistics: for test fixtures only."""
        torch.manual_seed(seed)
        return cls(Normalised(ConcentrationCnn(), (0.0, 0.0, 0.0), (1.0, 1.0, 1.0)))

    def write(self, folder, tube):
        """Write folder/<tube>.onnx and return its path."""
        path = Path(folder) / f"{tube}.onnx"
        path.parent.mkdir(parents=True, exist_ok=True)
        torch.onnx.export(
            self._network,
            torch.zeros(1, 3, SIZE, SIZE),
            str(path),
            input_names=["crop"],
            output_names=["concentration"],
            opset_version=OPSET,
            dynamo=False,
        )
        return path


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument("--tube", required=True, help="tube name, the file is <tube>.onnx")
    parser.add_argument("--out", required=True, help="folder to write into")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--weights", help="torch.save file with state_dict, mean and std")
    source.add_argument("--random", action="store_true", help="random weights, tests only")
    args = parser.parse_args()
    exporter = CnnExporter.random() if args.random else CnnExporter.from_weights(args.weights)
    print(f"wrote {exporter.write(args.out, args.tube)}")


if __name__ == "__main__":
    main()
