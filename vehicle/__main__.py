"""Launch the PowerOn Pi vehicle client from the project root."""

import sys

from .remote.__main__ import main


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:] or ["manual"]))
