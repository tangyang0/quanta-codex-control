"""Run the offline walkthrough from the repository root."""

import json
from .preview import preview

if __name__ == "__main__":
    print(json.dumps(preview(), indent=2))
