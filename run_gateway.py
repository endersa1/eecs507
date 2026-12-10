import asyncio
from pathlib import Path
from geoscope_gateway.pignet import pignet, maintain_mqtt

DATA_DIR = Path.home() / "geomcu-data"

asyncio.run(
    maintain_mqtt(
        pignet,
        root_dir=str(DATA_DIR),
        broker_host="127.0.0.1",
        broker_port=1883
    )
)
