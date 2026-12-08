"""The package types of `rover create`."""

from .base import PackageSpec
from .cpp import CppTemplate
from .interface import InterfaceTemplate
from .library import LibraryTemplate
from .node import NodeTemplate

TEMPLATES = {
    "python": NodeTemplate,
    "library": LibraryTemplate,
    "cpp": CppTemplate,
    "interface": InterfaceTemplate,
}

__all__ = ["TEMPLATES", "PackageSpec"]
