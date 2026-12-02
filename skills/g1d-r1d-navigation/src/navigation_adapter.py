"""R1-D preview adapter; implement a separate verified SDK adapter for hardware."""

from common.runtime import PreviewAdapter


class NavigationAdapter(PreviewAdapter):
    """Return preview feedback without connecting to a robot."""
