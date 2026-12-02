#!/usr/bin/env python3
"""Print a macro matching C/C++ Include Guard's default GUID mode."""

from uuid import uuid4


def main() -> None:
    """Generate a UUID v4 and normalize it to a C++ macro identifier."""
    guid = str(uuid4())
    # Match the extension's default Prevent Decimal setting.
    first = "ABCDEF"[int(guid[0], 16) % 6]
    print(first + guid[1:].upper().replace("-", "_"))


if __name__ == "__main__":
    main()
