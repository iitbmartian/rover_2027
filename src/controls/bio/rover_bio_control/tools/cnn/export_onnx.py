"""Write the ONNX file of one tube's concentration CNN, for the rover's assay_model (needs PyTorch).

    python export_onnx.py --tube t2_dpa --weights t2_dpa.pt --out models/
    python export_onnx.py --tube random_cnn --random --out <fixtures>   # test fixtures only

A weights file is a torch.save of {"state_dict": ..., "mean": [r, g, b], "std": [r, g, b]}, the
statistics of the 0..1 RGB training crops. --random weights are never used on the rover.
"""

import argparse
from pathlib import Path

import torch
import yaml
from concentration_cnn import ConcentrationCnn, Normalised

OPSET = 13
# the file whose cnn_input_size assay_model reads: the export uses the same size
CONFIG = Path(__file__).resolve().parents[6] / "configs" / "bio" / "nodes" / "assay_model.yaml"


def input_size():
    """Square crop size in px, cnn_input_size of configs/bio/nodes/assay_model.yaml."""
    values = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    return int(values["assay_model"]["ros__parameters"]["cnn_input_size"])


class CnnExporter:
    """Exports a network as <tube>.onnx: input "crop" 1 x 3 x size x size, output "concentration".

    Example:
        CnnExporter(Normalised(network, mean, std), input_size()).write(Path("models"), "t2_dpa")
    """

    def __init__(self, network, size):
        self._network = network.eval()
        self._size = size  # px

    @classmethod
    def from_weights(cls, path, size):
        """The normalised network of a weights file, exported at size px."""
        saved = torch.load(path, map_location="cpu")
        network = ConcentrationCnn()
        network.load_state_dict(saved["state_dict"])
        return cls(Normalised(network, saved["mean"], saved["std"]), size)

    @classmethod
    def random(cls, size, seed=0):
        """Random weights and plain statistics, exported at size px: for test fixtures only."""
        torch.manual_seed(seed)
        return cls(Normalised(ConcentrationCnn(), (0.0, 0.0, 0.0), (1.0, 1.0, 1.0)), size)

    def write(self, folder, tube):
        """Write folder/<tube>.onnx and return its path."""
        path = Path(folder) / f"{tube}.onnx"
        path.parent.mkdir(parents=True, exist_ok=True)
        torch.onnx.export(
            self._network,
            torch.zeros(1, 3, self._size, self._size),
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
    size = input_size()
    if args.random:
        exporter = CnnExporter.random(size)
    else:
        exporter = CnnExporter.from_weights(args.weights, size)
    print(f"wrote {exporter.write(args.out, args.tube)}")


if __name__ == "__main__":
    main()
