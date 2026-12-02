import gc

import pytest


@pytest.fixture(autouse=True)
def collect_refused_nodes():
    """A node whose constructor refused a parameter is garbage: free it before the next test.

    The adapter tests share one process with the wheel tests, which are timing sensitive.
    """
    yield
    gc.collect()
