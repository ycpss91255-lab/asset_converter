"""Errors shared by conversion frontends and backends."""


class ConvertError(ValueError):
    """Conversion failed or silently lost geometry."""
