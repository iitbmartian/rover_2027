"""The error every configuration problem raises."""


class ConfigError(ValueError):
    """A value is missing, given twice or wrong; the message names the file and the key.

    Example:
        >>> str(ConfigError("can/boards.yaml: boards.fr is given twice"))
        'can/boards.yaml: boards.fr is given twice'
    """
