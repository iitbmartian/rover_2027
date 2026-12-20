"""PlotRenderer: concentration against time, one line per tube, as PNG bytes."""

import math

import cv2
import numpy as np
import pytest
from rover_bio_control.assay_supervisor.plot_renderer import PlotRenderer
from rover_bio_control.assay_supervisor.reading_history import ReadingHistory

pytestmark = pytest.mark.unit

DPI = 100  # dots per inch, as configs/bio/nodes/assay_supervisor.yaml has it

PNG_START = b"\x89PNG\r\n\x1a\n"


def size_of(png):
    assert png.startswith(PNG_START)
    image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
    return image.shape[1], image.shape[0]


def test_an_empty_history_is_a_valid_png_of_the_set_size():
    renderer = PlotRenderer(400, 300, DPI)
    assert size_of(renderer.render(ReadingHistory())) == (400, 300)
    assert renderer.message(ReadingHistory()) == "no samples yet"


def test_all_nan_says_no_model_yet():
    history = ReadingHistory()
    history.add(1.0, {"t1": math.nan, "t2": math.nan})
    renderer = PlotRenderer(400, 300, DPI)
    assert renderer.message(history) == "no model yet"
    assert size_of(renderer.render(history)) == (400, 300)


def test_one_point_draws_a_plot():
    history = ReadingHistory()
    history.add(1.0, {"t1": 0.5})
    renderer = PlotRenderer(320, 240, DPI)
    assert renderer.message(history) is None
    assert size_of(renderer.render(history)) == (320, 240)


def test_never_a_gui_backend():
    import matplotlib

    PlotRenderer(100, 100, DPI).render(ReadingHistory())
    assert matplotlib.get_backend().lower() == "agg"


@pytest.mark.parametrize("dpi", [50, 200])
def test_the_pixel_size_holds_at_any_dpi(dpi):
    history = ReadingHistory()
    assert size_of(PlotRenderer(400, 300, dpi).render(history)) == (400, 300)
