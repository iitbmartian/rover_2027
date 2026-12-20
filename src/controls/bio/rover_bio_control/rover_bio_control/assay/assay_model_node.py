"""assay_model: one concentration per tube from one biobox frame, as a service. Holds no run state.

Serves EstimateConcentration on the placeholder estimate (configs/bio/names.yaml). Values come from
configs/bio/nodes/assay_model.yaml: the tubes, the frame size, the tube boxes of each box and each
tube's model. A tube without trained weights reads NaN.
"""

from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rover_configs import BoardFile
from rover_msgs.msg import TubeReading
from rover_msgs.srv import EstimateConcentration
from rover_node_kit.node.parameters import NodeParameters, RequiredSettings
from rover_node_kit.node.runner import NodeProcess

from rover_bio_control.assay.cnn.cnn_model import CnnModel
from rover_bio_control.assay.tube_boxes import SIDES, TubeBoxError, TubeBoxes
from rover_bio_control.assay.tube_estimator import EstimateError, TubeEstimator
from rover_bio_control.settings import PACKAGE, PackageFiles


class AssayModelNode(Node):
    """Crops the tube boxes of the asked box out of the frame and runs each tube's model.

    Example:
        ros2 run rover_bio_control assay_model --ros-args \
            --params-file configs/bio/nodes/assay_model.yaml
    """

    def __init__(self, **node_kwargs):
        super().__init__("assay_model", **node_kwargs)
        self._settings = RequiredSettings(self, PackageFiles.source(self.get_name()))
        self._names = []  # every value read, only at start
        self._tubes = [str(t) for t in self._read("tubes")]
        width, height = int(self._read("image_width")), int(self._read("image_height"))
        board = BoardFile.load(self._read("board_file") or None)
        count = len(board.require("box_addresses"))  # boxes 1 to count, as in box_supervisor
        boxes = {box: self._tube_boxes(box, width, height) for box in range(1, count + 1)}
        self._estimator = TubeEstimator(boxes, self._model())
        NodeParameters.guard(self, (), fixed=tuple(self._names))
        self.create_service(EstimateConcentration, "estimate", self.on_estimate)

    def _read(self, name):
        self._names.append(name)
        return self._settings.read(name)

    def _tube_boxes(self, box, width, height):
        prefix = f"tube_boxes.box{box}."
        values = {
            f"{t}.{side}": self._read(f"{prefix}{t}.{side}") for t in self._tubes for side in SIDES
        }
        return TubeBoxes.from_parameters(self._tubes, width, height, values)

    def _model(self):
        weights = {t: str(self._read(f"model.{t}.weights")) for t in self._tubes}
        for tube in self._tubes:
            unit = self._read(f"model.{tube}.unit")
            told = weights[tube] or "no trained model, reads NaN"
            self.get_logger().info(f"{tube}: {told} (unit {unit})")
        share = get_package_share_directory(PACKAGE)
        size = int(self._read("cnn_input_size"))
        warn = self.get_logger().warning
        return CnnModel.from_settings(self._tubes, weights, share, size, warn)

    def on_estimate(self, request, response):
        """One reading per tube in the configured order, or success false and the reason."""
        try:
            values = self._estimator.estimate(int(request.box), bytes(request.frame.data))
        except (EstimateError, TubeBoxError) as error:
            response.success, response.message = False, str(error)
            self.get_logger().warning(f"estimate refused: {error}")
            return response
        response.tubes = [TubeReading(tube=t, value=float(v)) for t, v in values.items()]
        response.success, response.message = True, f"box {request.box}: {len(values)} tubes"
        return response


def main():
    NodeProcess.run(AssayModelNode)


if __name__ == "__main__":
    main()
